# /home/mrak/projects/ESP-IDF/esp-router2/components/udp_core/CMakeLists.txt
idf_component_register(
    SRCS "udp_core.c"
    INCLUDE_DIRS "include"
    REQUIRES
        lwip
        esp_timer
        freertos
        data_engine
)