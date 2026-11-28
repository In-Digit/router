// /home/mrak/projects/ESP-IDF/esp-router2/components/data_engine/include/data_engine.h
#pragma once

#include <cstdint>
#include <cstdbool>

#include "esp_err.h"
#include "telemetry.h"

// Вперёд-объявление: OBDEngine — C++ класс из obd_engine.
// Не тянем obd_engine.h сюда, чтобы не раздувать зависимости.
class OBDEngine;

/**
 * Очередь PID'ов. Порт 1:1 из старой Arduino-прошивки (DataEngine).
 *
 * Интервалы (не менять — проверено годом эксплуатации):
 *   0110 (MAF)      — 300 мс, приоритет 1
 *   010D (Speed)    — 300 мс, приоритет 2
 *   010C (RPM)      — 500 мс, приоритет 3
 *   0105 (Coolant)  — 15000 мс, приоритет 4
 *   ATRV (Voltage)  — 15000 мс, приоритет 4
 *
 * Правила выбора:
 *   1. Если MAF просрочен — выбирается всегда ("гарантия MAF").
 *   2. Иначе — PID с максимальной просрочкой (max elapsed).
 *
 * Без сглаживания. ESP отдаёт сырые значения.
 */

typedef struct {
    const char* command;            // PID или AT-команда
    uint16_t    interval_ms;        // целевой интервал опроса
    uint8_t     priority;           // 1 = высший, 4 = низкий
    uint32_t    last_request_ms;    // millis() последнего запроса
    void (*update_telemetry)(telemetry_t* data, float value);
} pid_record_t;

/**
 * Инициализация очереди PID'ов.
 * @param obd Указатель на OBDEngine (создаётся в main).
 * @return ESP_OK при успехе.
 */
esp_err_t data_engine_begin(OBDEngine* obd);

/**
 * Основной такт. Вызывать каждые ~50 мс из data_task.
 * 1. Выбирает следующий PID по правилам очереди.
 * 2. Запрашивает через obd_engine.readPIDWithTime().
 * 3. При успехе — обновляет telemetry_t и last_*_response_ms.
 */
void data_engine_process(void);