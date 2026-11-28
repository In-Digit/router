# /home/mrak/projects/ESP-IDF/esp-router2/components/sensors/CMakeLists.txt
idf_component_register(
    SRCS "sensors.c"
    INCLUDE_DIRS "include"
    REQUIRES
        driver
        esp_adc
        esp_driver_rmt
        data_engine
        nvs_flash
        esp_timer
        freertos
)