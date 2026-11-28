// /home/mrak/projects/ESP-IDF/esp-router2/components/data_engine/telemetry.c
#include "telemetry.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static telemetry_t s_telemetry;
static SemaphoreHandle_t s_mutex = NULL;

void telemetry_init(void) {
    memset(&s_telemetry, 0, sizeof(s_telemetry));
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
    }
}

bool telemetry_lock(uint32_t timeout_ms) {
    if (s_mutex == NULL) return false;
    return xSemaphoreTake(s_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void telemetry_unlock(void) {
    if (s_mutex != NULL) {
        xSemaphoreGive(s_mutex);
    }
}

telemetry_t* telemetry_get(void) {
    return &s_telemetry;
}