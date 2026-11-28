# /home/mrak/projects/ESP-IDF/esp-router2/components/fuel_counter/CMakeLists.txt
idf_component_register(
    SRCS "fuel_counter.c"
    INCLUDE_DIRS "include"
    REQUIRES
        data_engine
        calibration
        nvs_flash
        esp_timer
        freertos
)