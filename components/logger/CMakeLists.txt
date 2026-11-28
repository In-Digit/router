# /home/mrak/projects/ESP-IDF/esp-router2/components/logger/CMakeLists.txt
idf_component_register(
    SRCS "logger.c"
    INCLUDE_DIRS "include"
    REQUIRES
        driver
        log
        freertos
)