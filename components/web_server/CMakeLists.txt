# /home/mrak/projects/ESP-IDF/esp-router2/components/web_server/CMakeLists.txt
idf_component_register(
    SRCS "web_server.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_http_server
        esp_wifi
        esp_netif
        esp_timer
        nvs_flash
        json
        freertos
        data_engine
        udp_core
        device_registry
        wifi_ap
        calibration
        sensors
    EMBED_TXTFILES "index.html" "admin.html"
)