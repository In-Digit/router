# /home/mrak/projects/ESP-IDF/esp-router2/components/gear_detector/CMakeLists.txt
idf_component_register(
    SRCS "gear_detector.c"
    INCLUDE_DIRS "include"
    REQUIRES
        data_engine
        esp_timer
        freertos
)