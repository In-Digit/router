# /home/mrak/projects/ESP-IDF/esp-router2/components/obd_engine/CMakeLists.txt
idf_component_register(
    SRCS "obd_engine.cpp" "parser.cpp"
    INCLUDE_DIRS "include"
    REQUIRES
        bt
        esp_timer
        freertos
)