# /home/mrak/projects/ESP-IDF/esp-router2/components/calibration/CMakeLists.txt
idf_component_register(
    SRCS "calibration.c"
    INCLUDE_DIRS "include"
    REQUIRES
        nvs_flash
        data_engine
        freertos
)