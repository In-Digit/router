# /home/mrak/projects/ESP-IDF/esp-router2/components/device_registry/CMakeLists.txt
idf_component_register(
    SRCS "device_registry.c"
    INCLUDE_DIRS "include"
    REQUIRES
        nvs_flash
        freertos
)