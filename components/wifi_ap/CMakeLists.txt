# /home/mrak/projects/ESP-IDF/esp-router2/components/wifi_ap/CMakeLists.txt
idf_component_register(
    SRCS "wifi_ap.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_wifi
        esp_netif
        esp_event
        esp_timer
        driver
        esp_system
        esp_hw_support
        heap
)