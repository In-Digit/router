// /home/mrak/projects/ESP-IDF/esp-router2/components/gear_detector/include/gear_detector.h
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Детектор передачи АКПП 4F27E (Ford Focus 2001, 2.0 AT).
 *
 * Чистая физика: отношение rpm/speed сравнивается с эталонным для каждой
 * передачи (nominal = передаточное * главная_пара * k).
 *
 * Режимы (по возрастанию приоритета):
 *   1. Нормальное детектирование по ratio, гистерезис 2 сек.
 *   2. Удержание last_known_gear, если кандидата нет.
 *   3. Догадка по скорости (практические диапазоны 4F27E).
 *   4. gear = 1, confidence 20 (движение есть, передачу не поняли).
 *
 * Правила:
 *   - speed == 0 -> gear = 0 (N/P), confidence 100.
 *   - 0 < speed <= 10 -> gear = 1, confidence 100 (проскальзывание).
 *   - speed > 10 -> режимы 1-4. Ноль при движении ЗАПРЕЩЁН.
 *   - O/D Off не детектим: у модулей выше есть прямой датчик кнопки.
 *
 * confidence — индикатор режима, не гарантия:
 *   90 — нормальное детектирование
 *   60 — удержание
 *   40 — догадка по скорости
 *   20 — движение есть, передачу не поняли
 *
 * Вход: telemetry.rpm / telemetry.speed_kmh / valid_* (читает process).
 * Выход: telemetry.gear / gear_confidence / valid_gear (пишет process).
 *
 * Частота вызова: из data_task после data_engine_process, каждые 50 мс.
 * Дёшево: чистая арифметика, без аллокаций.
 */

esp_err_t gear_detector_begin(void);

/**
 * Основной такт. Читает telemetry под мьютексом, обновляет gear.
 * Если valid_rpm или valid_speed ложны — не трогает gear, valid_gear = false.
 */
void gear_detector_process(void);

#ifdef __cplusplus
}
#endif