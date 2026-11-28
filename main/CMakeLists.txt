# /home/mrak/projects/ESP-IDF/esp-router2/main/CMakeLists.txt
idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        logger
        wifi_ap
        obd_engine
        pid_calibrator
        data_engine
        gear_detector
        fuel_counter
        calibration
        sensors
        device_registry
        udp_core
        web_server
        nvs_flash
        esp_timer
        esp_system
        heap
)