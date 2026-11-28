// /home/mrak/projects/ESP-IDF/esp-router2/components/sensors/include/sensors.h
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Датчики микроклимата.
 *
 * Три датчика:
 *   - NTC на лобовом стекле (ADC1, GPIO34). Опрос 1 Гц.
 *     Термопрокладка вне обдува печкой — меряет поверхность стекла.
 *   - H11 салон (DHT11, GPIO25, RMT). Опрос 7 с.
 *   - H11 улица (DHT11, GPIO26, RMT). Опрос 10 мин.
 *
 * Точка росы считается по T/RH салона. Флаг конденсата:
 *   T_glass < T_dew - 1 -> true; T_glass > T_dew + 1 -> false;
 *   между — предыдущее состояние (гистерезис 2 °C, то есть ±1).
 *
 * Калибровка:
 *   - NTC: 3 точки {raw_mv, real_c_x10}. Применяются только ВСЕ ТРИ сразу.
 *     Меньше — дефолтная бета-формула (B=3950, R25=10k, R_series=10k).
 *     Интерполяция между соседними точками, вне диапазона — крайняя точка
 *     как константа, без экстраполяции.
 *   - H11: one-point offset температуры (в десятых градуса). Влажность
 *     не калибруется.
 *
 * Отсутствие датчика — не ошибка системы:
 *   - статус PRESENT / ABSENT / ERROR, проверка при begin + раз в минуту;
 *   - ABSENT не блокирует data_task, поля в telemetry не выставляются;
 *   - ESP_ERROR_CHECK на датчиках НЕ используется.
 *
 * Внутри системы только °C (int8) и % RH (uint8). Калибровочные значения
 * хранятся в десятых градуса (int16) для точности.
 */

typedef enum {
    SENSOR_STATUS_ABSENT = 0,
    SENSOR_STATUS_PRESENT = 1,
    SENSOR_STATUS_ERROR = 2,
} sensor_status_t;

/**
 * Инициализация: ADC1, RMT каналы, NVS (калибровка NTC, offset H11).
 * Возвращает ESP_OK всегда, даже если ни одного датчика нет.
 */
esp_err_t sensors_begin(void);

/**
 * Основной такт. Вызывать из data_task каждые 50 мс.
 * Внутри — планировщик по таймерам: NTC 1 Гц, cabin H11 7 с, outside 10 мин,
 * перепроверка ABSENT раз в минуту. Результаты пишет в telemetry.
 */
void sensors_process(void);

/** Статус датчиков (для диагностики). */
sensor_status_t sensors_get_status_ntc(void);
sensor_status_t sensors_get_status_cabin(void);
sensor_status_t sensors_get_status_outside(void);

// ---------------------------------------------------------------------------
// Калибровка NTC (3 точки)
// ---------------------------------------------------------------------------

/**
 * Установить точку калибровки NTC.
 * @param index 0..2
 * @param real_c_x10 реальная температура × 10 (например, 215 = 21.5 °C)
 * Текущее сырое напряжение NTC (мВ) запоминается как raw для этой точки.
 * После установки всех трёх точек калибровка применяется автоматически.
 */
esp_err_t sensors_ntc_set_point(int index, int16_t real_c_x10);

/** Сбросить все точки калибровки NTC. */
esp_err_t sensors_ntc_reset_points(void);

/** Сколько точек NTC заполнено (0..3). */
int sensors_ntc_get_point_count(void);

// ---------------------------------------------------------------------------
// Калибровка H11 (one-point offset температуры)
// ---------------------------------------------------------------------------

/**
 * Установить offset температуры для H11.
 * @param is_cabin true = салон, false = улица
 * @param offset_c_x10 offset × 10 (например, -15 = -1.5 °C)
 */
esp_err_t sensors_h11_set_offset(bool is_cabin, int16_t offset_c_x10);

/** Сбросить offset температуры H11 в 0. */
esp_err_t sensors_h11_reset_offset(bool is_cabin);

/** Текущий offset температуры H11 (в десятых градуса). */
int16_t sensors_h11_get_offset(bool is_cabin);

#ifdef __cplusplus
}
#endif