# /home/mrak/projects/ESP-IDF/esp-router2/components/data_engine/CMakeLists.txt
idf_component_register(
    SRCS "data_engine.cpp" "telemetry.c"
    INCLUDE_DIRS "include"
    REQUIRES
        obd_engine
        pid_calibrator
        esp_timer
        freertos
)