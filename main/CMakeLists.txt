idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_wifi
        esp_event
        esp_netif
        nvs_flash
        esp_http_server
        lwip
        esp_timer
        app_update
        esp_system
        esp_ringbuf
    EMBED_TXTFILES "index.html"
)
