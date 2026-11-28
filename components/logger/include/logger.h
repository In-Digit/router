// /home/mrak/projects/ESP-IDF/esp-router2/components/logger/include/logger.h
#pragma once

#include <stdbool.h>

#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Механический выключатель логов.
 *
 * Идея: замкнул пин на GND — логи есть во всём коде, разомкнул — тишина.
 * Никаких перепрошивок, никаких меню. Просто джампер.
 *
 * Пин: GPIO27, INPUT_PULLUP.
 *   LOW  (замкнут на GND)  -> логи ВКЛЮЧЕНЫ
 *   HIGH (разомкнут)       -> логи ВЫКЛЮЧЕНЫ
 *
 * Использование в коде:
 *   LOG_I(TAG, "fuel_counter: до расчёта fuel_consumed_ml=%.1f dt_sec=%.3f",
 *         s_fuel_consumed_ml, dt_sec);
 *
 * Стоимость при выключенных логах — один branch на вызов.
 * Форматирование (snprintf внутри ESP_LOGx) не выполняется.
 *
 * ВАЖНО: сам logger внутри использует ESP_LOGx напрямую (не LOG_x),
 * иначе при выключенных логах не увидим даже ошибку инициализации пина.
 */

/**
 * Инициализация выключателя. Читает GPIO27 и запоминает состояние в RAM.
 * Вызывать один раз в app_main до первого LOG_x.
 * Если пин не сконфигурирован — логи считаются ВЫКЛЮЧЕННЫМИ (безопасный дефолт).
 */
void logger_init(void);

/**
 * Текущее состояние выключателя.
 * Инлайн — чтобы компилятор встроил проверку в макрос без вызова функции.
 */
static inline bool logger_is_enabled(void) {
    extern bool s_logger_enabled;
    return s_logger_enabled;
}

/**
 * Макросы. Проверка ПЕРЕД вызовом ESP_LOGx, чтобы не тратить CPU на
 * форматирование при выключенных логах.
 */
#define LOG_I(tag, fmt, ...) do { \
    if (logger_is_enabled()) { \
        ESP_LOGI(tag, fmt, ##__VA_ARGS__); \
    } \
} while (0)

#define LOG_W(tag, fmt, ...) do { \
    if (logger_is_enabled()) { \
        ESP_LOGW(tag, fmt, ##__VA_ARGS__); \
    } \
} while (0)

#define LOG_E(tag, fmt, ...) do { \
    if (logger_is_enabled()) { \
        ESP_LOGE(tag, fmt, ##__VA_ARGS__); \
    } \
} while (0)

#define LOG_D(tag, fmt, ...) do { \
    if (logger_is_enabled()) { \
        ESP_LOGD(tag, fmt, ##__VA_ARGS__); \
    } \
} while (0)

#ifdef __cplusplus
}
#endif