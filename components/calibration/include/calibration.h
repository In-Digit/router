// /home/mrak/projects/ESP-IDF/esp-router2/components/calibration/include/calibration.h
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Калибровочные коэффициенты.
 *
 * Три независимых коэффициента, живут в NVS, применяются в fuel_counter:
 *   k_fuel  — поправка расхода топлива. Калибруется по реальному количеству
 *             залитых литров (метод от полного до полного — забота пользователя).
 *   k_odo   — поправка пробега к приборке. Калибруется по показанию одометра
 *             (n1 миль). Приборка стабильна на одном маршруте, GPS плавает.
 *   k_tire  — поправка на резину. Калибруется по GPS на длинном известном
 *             маршруте (1432 км до Мурманска). Компенсирует систематическую
 *             ошибку приборки.
 *
 * Итоговый коэффициент пробега = k_odo * k_tire.
 *
 * Внутри системы ТОЛЬКО км и метры. Мили существуют ровно в поле ввода
 * админки (n1), перевод: n1 * 1609.344 м.
 *
 * Снапшот базы: кнопка в админке запоминает текущее значение счётчика
 * (distance_m или fuel_consumed_ml) в NVS. При вводе эталона считается
 * дельта от базы, а не от нуля. Это позволяет калибровать повторно,
 * не сбивая предыдущую калибровку.
 *
 * Мультипликативность: новый коэффициент = старый * (эталон / измерено).
 * Накопленное не пересчитывается задним числом — только новые приращения.
 */

esp_err_t calibration_begin(void);

/** Текущие коэффициенты (всегда валидны после begin). */
float calibration_get_fuel(void);
float calibration_get_odo(void);
float calibration_get_tire(void);

/** Итоговый коэффициент пробега = k_odo * k_tire. */
float calibration_get_distance(void);

/** Снапшот текущего значения счётчика как базы для калибровки. */
esp_err_t calibration_snapshot_odo(void);
esp_err_t calibration_snapshot_fuel(void);
esp_err_t calibration_snapshot_tire(void);

/**
 * Применить калибровку.
 * @param real_miles показание одометра в милях (переводится в метры: * 1609.344)
 * @return ESP_OK, ESP_ERR_INVALID_STATE (нет базы), ESP_ERR_INVALID_ARG (эталон <= 0)
 */
esp_err_t calibration_apply_odo(float real_miles);

/**
 * @param real_liters реально потрачено литров (переводится в мл: * 1000)
 */
esp_err_t calibration_apply_fuel(float real_liters);

/**
 * @param gps_km расстояние по GPS в км (переводится в метры: * 1000)
 */
esp_err_t calibration_apply_tire(float gps_km);

/** Сброс всех коэффициентов в 1.0 (базы не трогаются). */
esp_err_t calibration_reset(void);

#ifdef __cplusplus
}
#endif