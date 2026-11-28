// /home/mrak/projects/ESP-IDF/esp-router2/components/fuel_counter/include/fuel_counter.h
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Монотонные счётчики топлива и пробега.
 *
 * ESP — это "атомные часы" топлива и пробега (см. парадигму "UTC топлива").
 * Счётчики только растут. ESP не знает, что такое бак или одометр —
 * интерпретация на клиентах (ноут, модули).
 *
 * NVS раз в 60 сек. Потеря при перезагрузке — максимум минута.
 */

/**
 * Инициализация. Загружает счётчики из NVS.
 * Требует, чтобы nvs_flash_init() был уже выполнен в main.
 * @return ESP_OK при успехе (даже если NVS пустая — начнём с нуля).
 */
esp_err_t fuel_counter_begin(void);

/**
 * Основной такт интеграции. Вызывать каждые ~50 мс из data_task.
 * Читает telemetry_t, накапливает счётчики, пишет обратно.
 * Раз в 60 сек — сохранение в NVS.
 */
void fuel_counter_process(void);

/**
 * Принудительное сохранение в NVS.
 * Вызывать при graceful shutdown (если будет) или по команде.
 */
void fuel_counter_force_save(void);

#ifdef __cplusplus
}
#endif