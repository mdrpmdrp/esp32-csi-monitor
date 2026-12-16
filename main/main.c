#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "nvs.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

#define N 51
#define CAL 200
static const char *TAG="CSI";
static QueueHandle_t queue;
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;

static esp_ping_handle_t ping;
static bool connected;
static bool configured;
static unsigned retries;
static char setup_pass[17];

static uint8_t bssid[6];
static unsigned generation;
typedef struct { float a[N]; int rssi; unsigned gen; } frame_t;
typedef struct { float a[N], score, threshold, baseline; int rssi, pps, remaining; bool motion, ready; int64_t last; } state_t;
static state_t state={.threshold=3,.remaining=CAL};
static bool recal=true;
extern const char index_html_start[] asm("_binary_index_html_start");

static void csi_cb(void *ctx, wifi_csi_info_t *info) {
    if (!info || !info->buf || info->len<128) return;
    frame_t f; bool accept;
    portENTER_CRITICAL(&mux);
    accept=connected && memcmp(info->mac,bssid,6)==0; f.gen=generation;
    portEXIT_CRITICAL(&mux);
    if (!accept) return;
    // First 64 complex values: LLTF only, omit DC and guard bins.
    // ESP32 CSI layout: imaginary followed by real.
    // first_word_invalid affects bins 0 and 1; bin 1 is omitted as well.
    int k=0;
    for(int i=0;i<64;i++) {
        if(i<=1 || (i>=27 && i<=37)) continue;
        float q=info->buf[2*i], r=info->buf[2*i+1];
        f.a[k++]=sqrtf(q*q+r*r);
    }
    f.rssi=info->rx_ctrl.rssi;
    xQueueSend(queue,&f,0);
}
static void processing(void *arg) {
    frame_t f; float prev[N]={0}, mean=0,m2=0, smooth=0; int n=0,count=0; bool have=false;
    unsigned gen=0; int64_t tick=esp_timer_get_time(), hold=0;
    while(1) {
        bool got=xQueueReceive(queue,&f,pdMS_TO_TICKS(100))==pdTRUE;
        int64_t now=esp_timer_get_time();
        portENTER_CRITICAL(&mux);
        bool reset=recal || gen!=generation; recal=false; gen=generation;
        float threshold=state.threshold; bool online=connected;
        portEXIT_CRITICAL(&mux);
        if(reset) { n=0;mean=0;m2=0;smooth=0;have=false;hold=0;count=0; }
        if(got && online && f.gen==gen) {
            float avg=0, diff=0; for(int i=0;i<N;i++) avg+=f.a[i]; avg/=N;
            for(int i=0;i<N;i++) { float v=f.a[i]/fmaxf(avg,1); if(have) diff+=fabsf(v-prev[i]); prev[i]=v; }
            diff=100*diff/N;
            if(have) {
                smooth=0.8f*smooth+0.2f*diff;
                if(n<CAL) { n++; float d=smooth-mean; mean+=d/n; m2+=d*(smooth-mean); }
                else { float sd=sqrtf(fmaxf(m2/(CAL-1),0)); if(smooth>mean+threshold*fmaxf(sd,0.25f)) hold=now+1500000; }
            }
            have=true; count++;
            portENTER_CRITICAL(&mux);
            memcpy(state.a,f.a,sizeof(f.a)); state.rssi=f.rssi; state.last=now;
            portEXIT_CRITICAL(&mux);
        }
        portENTER_CRITICAL(&mux);
        state.score=smooth; state.baseline=mean; state.remaining=CAL-n; state.ready=n==CAL;
        state.motion=online && n==CAL && now<hold && now-state.last<2000000;
        if(reset) state.last=0;
        if(now-tick>=1000000) { state.pps=(int)(count*1000000LL/(now-tick)); count=0;tick=now; }
        portEXIT_CRITICAL(&mux);
    }
}
static void stop_ping(void) { if(ping) { esp_ping_stop(ping); esp_ping_delete_session(ping); ping=NULL; } }
static void events(void *arg,esp_event_base_t base,int32_t id,void *data) {
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_START && configured) esp_wifi_connect();
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED) {
        portENTER_CRITICAL(&mux); connected=false;generation++;recal=true;portEXIT_CRITICAL(&mux);
        stop_ping(); if(configured && ++retries<=5) esp_wifi_connect(); else { esp_wifi_set_mode(WIFI_MODE_APSTA); }
    }
    if(base==IP_EVENT && id==IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e=data; wifi_ap_record_t ap;
        if(esp_wifi_sta_get_ap_info(&ap)!=ESP_OK) return;
        stop_ping(); retries=0;
        portENTER_CRITICAL(&mux); memcpy(bssid,ap.bssid,6);connected=true;generation++;recal=true;portEXIT_CRITICAL(&mux);
        esp_wifi_set_mode(WIFI_MODE_STA);
        ESP_LOGI(TAG,"Dashboard: http://" IPSTR,IP2STR(&e->ip_info.ip));
        esp_ping_config_t cfg=ESP_PING_DEFAULT_CONFIG();
        ip_addr_set_ip4_u32(&cfg.target_addr,e->ip_info.gw.addr);
        cfg.count=0; cfg.interval_ms=50;cfg.timeout_ms=100;cfg.data_size=32;
        esp_ping_callbacks_t cb={0};
        if(esp_ping_new_session(&cfg,&cb,&ping)==ESP_OK) esp_ping_start(ping);
    }
}
static esp_err_t root(httpd_req_t *r) { httpd_resp_set_type(r,"text/html; charset=utf-8");return httpd_resp_sendstr(r,index_html_start); }
static esp_err_t api(httpd_req_t *r) {
    state_t s; bool online; portENTER_CRITICAL(&mux);s=state;online=connected;portEXIT_CRITICAL(&mux);
    bool fresh=online && s.last>0 && esp_timer_get_time()-s.last<2000000;
    char out[2048]; int p=snprintf(out,sizeof(out),"{\"fresh\":%s,\"ready\":%s,\"motion\":%s,\"rssi\":%d,\"pps\":%d,\"score\":%.3f,\"baseline\":%.3f,\"threshold\":%.2f,\"remaining\":%d,\"amplitude\":[",fresh?"true":"false",s.ready?"true":"false",fresh&&s.motion?"true":"false",s.rssi,s.pps,s.score,s.baseline,s.threshold,s.remaining);
    for(int i=0;i<N;i++) p+=snprintf(out+p,sizeof(out)-p,"%s%.2f",i?",":"",s.a[i]);
    snprintf(out+p,sizeof(out)-p,"]}");httpd_resp_set_type(r,"application/json");httpd_resp_set_hdr(r,"Cache-Control","no-store");return httpd_resp_sendstr(r,out);
}
static esp_err_t calibrate(httpd_req_t *r) { portENTER_CRITICAL(&mux);recal=true;portEXIT_CRITICAL(&mux);return httpd_resp_sendstr(r,"OK"); }
static esp_err_t settings(httpd_req_t *r) {
    char q[64],v[24],*end; if(httpd_req_get_url_query_str(r,q,sizeof(q))!=ESP_OK || httpd_query_key_value(q,"threshold",v,sizeof(v))!=ESP_OK) return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Missing threshold");
    float t=strtof(v,&end); if(end==v || *end || !isfinite(t)||t<0.5||t>20) return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Invalid threshold");
    portENTER_CRITICAL(&mux);state.threshold=t;portEXIT_CRITICAL(&mux);return httpd_resp_sendstr(r,"OK");
}

static bool authorized(httpd_req_t *r){char key[32];return httpd_req_get_hdr_value_str(r,"X-Admin-Key",key,sizeof(key))==ESP_OK && strcmp(key,setup_pass)==0;}
static esp_err_t deny(httpd_req_t *r){httpd_resp_set_status(r,"403 Forbidden");return httpd_resp_sendstr(r,"Invalid admin key");}
static void restart_task(void *arg){vTaskDelay(pdMS_TO_TICKS(1200));esp_restart();}
static esp_err_t restart_after(httpd_req_t *r){esp_err_t e=httpd_resp_sendstr(r,"Saved. Restarting...");xTaskCreate(restart_task,"restart",2048,NULL,3,NULL);return e;}
static esp_err_t wifi_save(httpd_req_t *r){
    if(!authorized(r))return deny(r);
    unsigned char buf[98];int total=r->content_len,off=0;
    if(total<2||total>98)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Invalid length");
    while(off<total){int n=httpd_req_recv(r,(char*)buf+off,total-off);if(n<=0)return ESP_FAIL;off+=n;}
    unsigned sl=buf[0],pl=buf[1];if(!sl||sl>32||pl>63||(pl&&pl<8)||2+sl+pl!=(unsigned)total)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Invalid credentials");
    wifi_config_t w={0};memcpy(w.sta.ssid,buf+2,sl);memcpy(w.sta.password,buf+2+sl,pl);
    nvs_handle_t h;esp_err_t e=nvs_open("csi",NVS_READWRITE,&h);if(e==ESP_OK){e=nvs_set_blob(h,"wifi",&w,sizeof(w));if(e==ESP_OK)e=nvs_commit(h);nvs_close(h);}if(e!=ESP_OK)return httpd_resp_send_err(r,HTTPD_500_INTERNAL_SERVER_ERROR,"NVS failed");return restart_after(r);
}
static esp_err_t ota(httpd_req_t *r){
    if(!authorized(r))return deny(r);
    const esp_partition_t *p=esp_ota_get_next_update_partition(NULL);if(!p||r->content_len<256||r->content_len>p->size)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Invalid firmware size");
    esp_ota_handle_t h;esp_err_t e=esp_ota_begin(p,r->content_len,&h);if(e!=ESP_OK)return httpd_resp_send_err(r,HTTPD_500_INTERNAL_SERVER_ERROR,"OTA begin failed");
    char buf[2048];size_t left=r->content_len;while(left){int n=httpd_req_recv(r,buf,left>sizeof(buf)?sizeof(buf):left);if(n<=0){esp_ota_abort(h);return ESP_FAIL;}e=esp_ota_write(h,buf,n);if(e!=ESP_OK){esp_ota_abort(h);return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"OTA write failed");}left-=n;}
    e=esp_ota_end(h);if(e!=ESP_OK)return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"Invalid app image");if(esp_ota_set_boot_partition(p)!=ESP_OK)return httpd_resp_send_err(r,HTTPD_500_INTERNAL_SERVER_ERROR,"Boot selection failed");return restart_after(r);
}

void app_main(void) {
    esp_err_t err=nvs_flash_init(); if(err==ESP_ERR_NVS_NO_FREE_PAGES||err==ESP_ERR_NVS_NEW_VERSION_FOUND){ESP_ERROR_CHECK(nvs_flash_erase());err=nvs_flash_init();} ESP_ERROR_CHECK(err);
    queue=xQueueCreate(32,sizeof(frame_t));configASSERT(queue);xTaskCreate(processing,"csi_process",4096,NULL,5,NULL);
    ESP_ERROR_CHECK(esp_netif_init());ESP_ERROR_CHECK(esp_event_loop_create_default());esp_netif_create_default_wifi_sta();esp_netif_create_default_wifi_ap();
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,events,NULL));ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,events,NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t wifi={0}, ap={0}; nvs_handle_t h;
    if(nvs_open("csi",NVS_READONLY,&h)==ESP_OK){size_t n=sizeof(wifi);configured=nvs_get_blob(h,"wifi",&wifi,&n)==ESP_OK && n==sizeof(wifi) && wifi.sta.ssid[0];nvs_close(h);}
    uint8_t mac[6]; ESP_ERROR_CHECK(esp_read_mac(mac,ESP_MAC_WIFI_STA));
    snprintf(setup_pass,sizeof(setup_pass),"CSI-%02X%02X%02X",mac[3],mac[4],mac[5]);
    snprintf((char*)ap.ap.ssid,sizeof(ap.ap.ssid),"ESP32-CSI-%02X%02X",mac[4],mac[5]);
    memcpy(ap.ap.password,setup_pass,strlen(setup_pass));ap.ap.authmode=WIFI_AUTH_WPA2_PSK;ap.ap.max_connection=2;ap.ap.channel=1;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,&ap));
    if(configured) ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA,&wifi));
    ESP_LOGI(TAG,"Setup AP: %s password: %s URL: http://192.168.4.1",ap.ap.ssid,setup_pass);
    ESP_ERROR_CHECK(esp_wifi_start());ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    wifi_csi_config_t c={.lltf_en=true,.htltf_en=false,.stbc_htltf2_en=false,.ltf_merge_en=false,.channel_filter_en=true,.manu_scale=false};
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&c));ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_cb,NULL));ESP_ERROR_CHECK(esp_wifi_set_csi(true));
    httpd_handle_t server=NULL;httpd_config_t hc=HTTPD_DEFAULT_CONFIG();hc.stack_size=8192;ESP_ERROR_CHECK(httpd_start(&server,&hc));
    httpd_uri_t routes[]={{.uri="/",.method=HTTP_GET,.handler=root},{.uri="/api/data",.method=HTTP_GET,.handler=api},{.uri="/api/calibrate",.method=HTTP_POST,.handler=calibrate},{.uri="/api/settings",.method=HTTP_POST,.handler=settings},{.uri="/api/wifi",.method=HTTP_POST,.handler=wifi_save},{.uri="/api/ota",.method=HTTP_POST,.handler=ota}};
    for(int i=0;i<6;i++) ESP_ERROR_CHECK(httpd_register_uri_handler(server,&routes[i]));
}
