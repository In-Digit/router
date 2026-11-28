# /home/mrak/projects/ESP-IDF/esp-router2/components/pid_calibrator/CMakeLists.txt
idf_component_register(
    SRCS "pid_calibrator.cpp"
    INCLUDE_DIRS "include"
    REQUIRES
        obd_engine
        nvs_flash
        freertos
)