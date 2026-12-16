#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

#define MAX_CSI 640
#define QDEPTH 16
#define MIN_HZ 20
#define MAX_HZ 100
#define DEFAULT_HZ 50
#define CAL_SAMPLES 200
#define PI 3.14159265358979323846f
static const char *TAG="CSI";
static QueueHandle_t csi_q;
static RingbufHandle_t metrics_rb;
static esp_ping_handle_t ping;
static httpd_handle_t server;
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static bool connected, recalibrate=true;
static uint8_t bssid[6];
static char admin_key[17]="";
static uint16_t requested_hz=DEFAULT_HZ, actual_hz;
static uint32_t csi_samples, invalid_frames, queue_overflows, sample_gaps, ping_sent, ping_received;
static int64_t last_csi_us;
static float calibration_sum;
static unsigned calibration_count;
static unsigned sequence;
static uint32_t rate_window_samples;
static int64_t rate_window_start;
#define VITAL_HISTORY 256
static float vital_history[VITAL_HISTORY];
static int64_t vital_times[VITAL_HISTORY];
static unsigned vital_count, vital_head;
static float previous_phase;
static bool previous_phase_valid;

typedef struct { int64_t timestamp_us; int8_t rssi; uint16_t len; uint8_t data[MAX_CSI]; } csi_frame_t;
typedef struct { float amplitude[MAX_CSI/2]; float phase[MAX_CSI/2]; uint16_t count; int rssi; int64_t timestamp_us; uint32_t sequence; } metric_t;
typedef struct { float score,baseline,threshold,heart_rate,resp_rate,vital_confidence; int rssi; uint32_t pps; bool motion,ready,fresh,vital_ready; int remaining; int64_t timestamp_us; } state_t;
static state_t state={.threshold=3,.remaining=CAL_SAMPLES};
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static void load_config(void) {
    nvs_handle_t n;
    if(nvs_open("csi",NVS_READWRITE,&n)!=ESP_OK)return;
    uint16_t hz=DEFAULT_HZ; nvs_get_u16(n,"rate",&hz);
    requested_hz=hz<MIN_HZ?MIN_HZ:hz>MAX_HZ?MAX_HZ:hz;
    size_t z=sizeof(bssid); nvs_get_blob(n,"bssid",bssid,&z);
    z=sizeof(admin_key); nvs_get_str(n,"admin",admin_key,&z); nvs_close(n);
}
static void save_rate(void) { nvs_handle_t n; if(nvs_open("csi",NVS_READWRITE,&n)==ESP_OK){nvs_set_u16(n,"rate",requested_hz);nvs_commit(n);nvs_close(n);} }
static bool no_bssid(void){for(int i=0;i<6;i++)if(bssid[i])return false;return true;}

static void csi_cb(void *ctx,wifi_csi_info_t *info) {
    if(!info||!info->buf||info->len<2||info->len>MAX_CSI||(info->len&1)){
        portENTER_CRITICAL_ISR(&lock);invalid_frames++;portEXIT_CRITICAL_ISR(&lock);return;
    }
    if(!no_bssid()&&memcmp(info->mac,bssid,6))return;
    csi_frame_t f={.timestamp_us=esp_timer_get_time(),.rssi=info->rx_ctrl.rssi,.len=info->len};
    memcpy(f.data,info->buf,info->len);
    portENTER_CRITICAL_ISR(&lock);csi_samples++;portEXIT_CRITICAL_ISR(&lock);
    if(xQueueSend(csi_q,&f,0)!=pdTRUE){portENTER_CRITICAL_ISR(&lock);queue_overflows++;portEXIT_CRITICAL_ISR(&lock);}
}
static void estimate_band(float low,float high,float step,float *frequency,float *confidence){
    unsigned n=vital_count<VITAL_HISTORY?vital_count:VITAL_HISTORY;if(n<128)return;unsigned start=vital_count==VITAL_HISTORY?vital_head:0;float mean=0;
    for(unsigned i=0;i<n;i++) { mean+=vital_history[(start+i)%VITAL_HISTORY]; }
    mean/=n;
    float best=0,total=0,best_hz=0;int64_t first=vital_times[start];
    for(float hz=low;hz<=high+0.001f;hz+=step){float re=0,im=0;for(unsigned i=0;i<n;i++){float t=(float)(vital_times[(start+i)%VITAL_HISTORY]-first)/1000000.0f;float a=2.0f*PI*hz*t;float x=vital_history[(start+i)%VITAL_HISTORY]-mean;re+=x*cosf(a);im-=x*sinf(a);}float mag=sqrtf(re*re+im*im);total+=mag;if(mag>best){best=mag;best_hz=hz;}}
    if(best>0){*frequency=best_hz;*confidence=best/(total+0.0001f);}
}
static void update_vitals(float phase,int64_t timestamp_us){
    if(previous_phase_valid){float delta=phase-previous_phase;while(delta>PI)delta-=2.0f*PI;while(delta<-PI)delta+=2.0f*PI;phase=previous_phase+delta;}
    previous_phase=phase;previous_phase_valid=true;vital_history[vital_head]=phase;vital_times[vital_head]=timestamp_us;vital_head=(vital_head+1)%VITAL_HISTORY;if(vital_count<VITAL_HISTORY)vital_count++;
    float heart_hz=0,resp_hz=0,heart_conf=0,resp_conf=0;estimate_band(0.8f,3.0f,0.1f,&heart_hz,&heart_conf);estimate_band(0.1f,0.5f,0.05f,&resp_hz,&resp_conf);
    if(vital_count>=128){state.heart_rate=heart_hz*60.0f;state.resp_rate=resp_hz*60.0f;state.vital_confidence=heart_conf<resp_conf?heart_conf:resp_conf;state.vital_ready=state.vital_confidence>=0.08f;}
}
static void process_frame(const csi_frame_t *f) {
    metric_t m={.count=f->len/2,.rssi=f->rssi,.timestamp_us=f->timestamp_us};
    float score=0;
    for(unsigned i=0;i<m.count;i++){int8_t in=(int8_t)f->data[i*2],qn=(int8_t)f->data[i*2+1];m.amplitude[i]=sqrtf((float)in*in+(float)qn*qn);m.phase[i]=atan2f(qn,in);score+=m.amplitude[i];}
    score=m.count?score/m.count:0;
    if(m.count)update_vitals(m.phase[m.count/2],f->timestamp_us);
    portENTER_CRITICAL(&lock);
    if(last_csi_us&&f->timestamp_us-last_csi_us>1000000/(requested_hz/2))sample_gaps++;
    last_csi_us=f->timestamp_us; m.sequence=++sequence;
    if(!rate_window_start)rate_window_start=f->timestamp_us;
    rate_window_samples++;
    if(f->timestamp_us-rate_window_start>=1000000){state.pps=(uint32_t)(rate_window_samples*1000000/(f->timestamp_us-rate_window_start));actual_hz=state.pps;rate_window_samples=0;rate_window_start=f->timestamp_us;}
    if(recalibrate||calibration_count<CAL_SAMPLES){calibration_sum+=score;calibration_count++;state.baseline=calibration_sum/calibration_count;state.remaining=CAL_SAMPLES-calibration_count;if(calibration_count>=CAL_SAMPLES)recalibrate=false;}
    state.score=score;state.rssi=f->rssi;state.fresh=true;state.ready=calibration_count>=CAL_SAMPLES;state.timestamp_us=f->timestamp_us;state.motion=state.ready&&!recalibrate&&fabsf(score-state.baseline)>state.threshold;
    portEXIT_CRITICAL(&lock);
    xRingbufferSend(metrics_rb,&m,sizeof(m),0);
}
static void processing(void *arg){csi_frame_t f;for(;;)if(xQueueReceive(csi_q,&f,portMAX_DELAY)==pdTRUE)process_frame(&f);}

static void ping_ok(esp_ping_handle_t h,void *arg){ping_received++;ping_sent++;}
static void ping_timeout(esp_ping_handle_t h,void *arg){ping_sent++;}
static void stop_ping(void){if(ping){esp_ping_stop(ping);esp_ping_delete_session(ping);ping=NULL;}}
static void start_ping(void){
    stop_ping();if(!connected)return;
    esp_netif_t *sta=esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");esp_netif_ip_info_t ip={0};if(!sta||esp_netif_get_ip_info(sta,&ip)!=ESP_OK||ip.ip.addr==0)return;
    char gateway[16];if(!ip4addr_ntoa_r((const ip4_addr_t *)&ip.gw,gateway,sizeof(gateway)))return;ip_addr_t target={0};if(!ipaddr_aton(gateway,&target))return;
    esp_ping_config_t c=ESP_PING_DEFAULT_CONFIG();c.target_addr=target;c.count=ESP_PING_COUNT_INFINITE;c.interval_ms=1000/(actual_hz?actual_hz:requested_hz);c.timeout_ms=c.interval_ms>10?c.interval_ms-2:8;
    esp_ping_callbacks_t cb={.on_ping_success=ping_ok,.on_ping_timeout=ping_timeout};
    if(esp_ping_new_session(&c,&cb,&ping)==ESP_OK)esp_ping_start(ping);
}
static void traffic_task(void *arg){actual_hz=requested_hz;for(;;){vTaskDelay(pdMS_TO_TICKS(10000));uint32_t ov;portENTER_CRITICAL(&lock);ov=queue_overflows;portEXIT_CRITICAL(&lock);if(ov&&actual_hz>MIN_HZ)actual_hz-=10;else actual_hz=requested_hz;start_ping();}}

static bool authorized(httpd_req_t *r){char k[32];size_t n=httpd_req_get_hdr_value_len(r,"X-Admin-Key");return n&&n<sizeof(k)&&httpd_req_get_hdr_value_str(r,"X-Admin-Key",k,sizeof(k))==ESP_OK&&!strcmp(k,admin_key);}
static esp_err_t deny(httpd_req_t *r){httpd_resp_set_status(r,"403 Forbidden");return httpd_resp_sendstr(r,"admin key required");}
static esp_err_t root(httpd_req_t *r){return httpd_resp_send(r,index_html_start,index_html_end-index_html_start);}
static esp_err_t api(httpd_req_t *r){
    state_t s;uint32_t cs,iv,ov,gp,ps,pr;int64_t ts;portENTER_CRITICAL(&lock);s=state;cs=csi_samples;iv=invalid_frames;ov=queue_overflows;gp=sample_gaps;ps=ping_sent;pr=ping_received;ts=last_csi_us;portEXIT_CRITICAL(&lock);
    int loss=ps?(int)((ps-(pr>ps?ps:pr))*100/ps):0;char j[1800];
    int n=snprintf(j,sizeof(j),"{\"fresh\":%s,\"ready\":%s,\"motion\":%s,\"rssi\":%d,\"score\":%.2f,\"baseline\":%.2f,\"threshold\":%.2f,\"remaining\":%d,\"pps\":%lu,\"requestedRate\":%u,\"actualRate\":%u,\"pingLoss\":%d,\"csiSamples\":%lu,\"invalidFrames\":%lu,\"sampleGaps\":%lu,\"queueOverflows\":%lu,\"lastTimestampUs\":%lld,\"vitalReady\":%s,\"heartRate\":%.1f,\"respRate\":%.1f,\"vitalConfidence\":%.2f}",s.fresh?"true":"false",s.ready?"true":"false",s.motion?"true":"false",s.rssi,s.score,s.baseline,s.threshold,s.remaining,(unsigned long)s.pps,requested_hz,actual_hz,loss,(unsigned long)cs,(unsigned long)iv,(unsigned long)gp,(unsigned long)ov,(long long)ts,s.vital_ready?"true":"false",s.heart_rate,s.resp_rate,s.vital_confidence);
    httpd_resp_set_type(r,"application/json");return httpd_resp_send(r,j,n);
}
static esp_err_t settings(httpd_req_t *r){
    if(!authorized(r))return deny(r);
    char q[64],v[12];int n=httpd_req_get_url_query_len(r);
    if(n<=0||n>=sizeof(q)||httpd_req_get_url_query_str(r,q,sizeof(q))!=ESP_OK)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"query required");
    if(httpd_query_key_value(q,"threshold",v,sizeof(v))==ESP_OK)state.threshold=strtof(v,NULL);
    if(httpd_query_key_value(q,"rate",v,sizeof(v))==ESP_OK){int x=atoi(v);if(x<MIN_HZ||x>MAX_HZ)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"rate must be 20..100");requested_hz=x;save_rate();actual_hz=x;start_ping();}
    return httpd_resp_sendstr(r,"ok");
}
static esp_err_t calibrate(httpd_req_t *r){if(!authorized(r))return deny(r);portENTER_CRITICAL(&lock);recalibrate=true;calibration_count=0;calibration_sum=0;state.ready=false;portEXIT_CRITICAL(&lock);return httpd_resp_sendstr(r,"calibrating");}
static esp_err_t wifi_save(httpd_req_t *r){if(!authorized(r))return deny(r);uint8_t b[98];int n=httpd_req_recv(r,(char*)b,sizeof(b));if(n<2||b[0]>32||b[1]>63||b[1]<8||n!=2+b[0]+b[1])return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"invalid Wi-Fi payload");nvs_handle_t h;if(nvs_open("wifi",NVS_READWRITE,&h)!=ESP_OK)return ESP_FAIL;char ssid[33]={0},pw[64]={0};memcpy(ssid,b+2,b[0]);memcpy(pw,b+2+b[0],b[1]);nvs_set_str(h,"ssid",ssid);nvs_set_str(h,"pw",pw);nvs_commit(h);nvs_close(h);httpd_resp_sendstr(r,"saved; restarting");vTaskDelay(pdMS_TO_TICKS(250));esp_restart();return ESP_OK;}
static esp_err_t restart_after(httpd_req_t *r){if(!authorized(r))return deny(r);esp_restart();return ESP_OK;}
static esp_err_t ota(httpd_req_t *r){if(!authorized(r))return deny(r);const esp_partition_t *p=esp_ota_get_next_update_partition(NULL);esp_ota_handle_t h;if(esp_ota_begin(p,OTA_SIZE_UNKNOWN,&h)!=ESP_OK)return ESP_FAIL;char b[1024];int n;while((n=httpd_req_recv(r,b,sizeof(b)))>0)if(esp_ota_write(h,b,n)!=ESP_OK){esp_ota_abort(h);return ESP_FAIL;}if(esp_ota_end(h)!=ESP_OK||esp_ota_set_boot_partition(p)!=ESP_OK)return ESP_FAIL;httpd_resp_sendstr(r,"updated; restarting");vTaskDelay(pdMS_TO_TICKS(250));esp_restart();return ESP_OK;}
static void configure_wifi(void){
    uint8_t mac[6];esp_wifi_get_mac(WIFI_IF_STA,mac);if(!admin_key[0]){snprintf(admin_key,sizeof(admin_key),"CSI-%02X%02X%02X",mac[3],mac[4],mac[5]);nvs_handle_t n;if(nvs_open("csi",NVS_READWRITE,&n)==ESP_OK){nvs_set_str(n,"admin",admin_key);nvs_commit(n);nvs_close(n);}}
    char ssid[33]={0},pw[64]={0};size_t a=sizeof(ssid),b=sizeof(pw);nvs_handle_t n;bool have=false;if(nvs_open("wifi",NVS_READONLY,&n)==ESP_OK){have=nvs_get_str(n,"ssid",ssid,&a)==ESP_OK;nvs_get_str(n,"pw",pw,&b);nvs_close(n);}
    wifi_config_t c={0};if(have){strncpy((char*)c.sta.ssid,ssid,sizeof(c.sta.ssid));strncpy((char*)c.sta.password,pw,sizeof(c.sta.password));esp_wifi_set_mode(WIFI_MODE_STA);esp_wifi_set_config(WIFI_IF_STA,&c);esp_wifi_start();esp_wifi_connect();}
    else{wifi_config_t ap={.ap={.max_connection=2,.authmode=WIFI_AUTH_WPA2_PSK,.channel=1}};snprintf((char*)ap.ap.ssid,sizeof(ap.ap.ssid),"ESP32-CSI-%02X%02X",mac[4],mac[5]);snprintf((char*)ap.ap.password,sizeof(ap.ap.password),"%s",admin_key);ap.ap.ssid_len=strlen((char*)ap.ap.ssid);esp_wifi_set_mode(WIFI_MODE_AP);esp_wifi_set_config(WIFI_IF_AP,&ap);esp_wifi_start();ESP_LOGI(TAG,"setup AP %s key %s",ap.ap.ssid,admin_key);}
}
static void events(void *arg,esp_event_base_t base,int32_t id,void *data){if(base==WIFI_EVENT&&id==WIFI_EVENT_STA_DISCONNECTED){connected=false;stop_ping();esp_wifi_connect();}if(base==IP_EVENT&&id==IP_EVENT_STA_GOT_IP){connected=true;start_ping();}if(base==WIFI_EVENT&&id==WIFI_EVENT_STA_CONNECTED){wifi_event_sta_connected_t *e=data;memcpy(bssid,e->bssid,6);}}
static void start_server(void){httpd_config_t c=HTTPD_DEFAULT_CONFIG();c.max_uri_handlers=8;httpd_start(&server,&c);httpd_uri_t u={.uri="/",.method=HTTP_GET,.handler=root};httpd_register_uri_handler(server,&u);u.uri="/api/data";u.handler=api;httpd_register_uri_handler(server,&u);u.uri="/api/settings";u.method=HTTP_POST;u.handler=settings;httpd_register_uri_handler(server,&u);u.uri="/api/calibrate";u.handler=calibrate;httpd_register_uri_handler(server,&u);u.uri="/api/wifi";u.handler=wifi_save;httpd_register_uri_handler(server,&u);u.uri="/api/ota";u.handler=ota;httpd_register_uri_handler(server,&u);u.uri="/api/restart";u.handler=restart_after;httpd_register_uri_handler(server,&u);}
void app_main(void){
    ESP_ERROR_CHECK(nvs_flash_init());load_config();ESP_ERROR_CHECK(esp_netif_init());ESP_ERROR_CHECK(esp_event_loop_create_default());esp_netif_create_default_wifi_sta();esp_netif_create_default_wifi_ap();wifi_init_config_t wc=WIFI_INIT_CONFIG_DEFAULT();ESP_ERROR_CHECK(esp_wifi_init(&wc));esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,events,NULL);esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,events,NULL);
    csi_q=xQueueCreate(QDEPTH,sizeof(csi_frame_t));metrics_rb=xRingbufferCreate(4096,RINGBUF_TYPE_NOSPLIT);configASSERT(csi_q&&metrics_rb);xTaskCreate(processing,"csi_process",8192,NULL,5,NULL);xTaskCreate(traffic_task,"traffic",3072,NULL,3,NULL);
    start_server();configure_wifi();
    wifi_csi_config_t cc={.lltf_en=true,.htltf_en=true,.stbc_htltf2_en=true,.ltf_merge_en=true,.channel_filter_en=true,.manu_scale=false,.shift=0};ESP_ERROR_CHECK(esp_wifi_set_csi_config(&cc));ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_cb,NULL));ESP_ERROR_CHECK(esp_wifi_set_csi(true));ESP_LOGI(TAG,"ready requested=%uHz",requested_hz);
}
