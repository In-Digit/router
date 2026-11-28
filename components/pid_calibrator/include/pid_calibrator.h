// /home/mrak/projects/ESP-IDF/esp-router2/components/pid_calibrator/include/pid_calibrator.h
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Forward declaration: OBDEngine — C++ класс.
// В C++ используем class, в C — typedef struct (непрозрачный указатель).
#ifdef __cplusplus
class OBDEngine;
#else
typedef struct OBDEngine OBDEngine;
#endif

/**
 * Калибратор таймингов опроса PID.
 *
 * Разово, при старте, ДО создания задач. Если в NVS есть таблица — просто
 * загружаем её и выходим. Если нет — блокирующий цикл замеров через ELM:
 *   - прогрев: один проход по всем PID (согласование протокола, кеш ELM/ЭБУ);
 *   - 100 кругов по группе MAF/Speed/RPM (не один PID подряд — иначе кеш
 *     на стороне ELM/ЭБУ занижает время ответа);
 *   - для каждого PID: медиана, отсечение выбросов > 3x медианы,
 *     максимум из оставшихся + 5 мс.
 *
 * Coolant и ATRV НЕ калибруются: они всегда фиксированные (5000/7000 мс),
 * потому что физика температуры и напряжения не требует частоты.
 *
 * Результат — в pid_timings_t. Для MAF/Speed/RPM это target-интервал
 * (пол 150 мс применяется в data_engine). Для Coolant/ATRV — фикс.
 *
 * Если калибровка не удалась — дефолты (300/300/500/5000/7000), в NVS
 * НЕ сохраняются, при следующем старте попробуем снова.
 *
 * В эмуляции не запускается: дефолты.
 */

typedef struct {
    uint16_t maf_ms;       // 0110
    uint16_t speed_ms;     // 010D
    uint16_t rpm_ms;       // 010C
    uint16_t coolant_ms;   // 0105 (фиксировано)
    uint16_t atrv_ms;      // ATRV (фиксировано)
} pid_timings_t;

/**
 * Инициализация: загрузка из NVS или калибровка.
 * Вызывать из app_main после успешного connectWithConfig,
 * до data_engine_begin и до создания задач.
 * @param obd указатель на OBDEngine (создаётся в main).
 * @return ESP_OK всегда (ошибка калибровки — это дефолты, а не отказ системы).
 */
esp_err_t pid_calibrator_begin(OBDEngine* obd);

/**
 * Текущие тайминги. Всегда валидны (после begin).
 */
const pid_timings_t* pid_calibrator_get(void);

/**
 * Стереть таблицу таймингов из NVS.
 * Не трогает calib_data (коэффициенты) и counters (топливо/пробег).
 * При следующем старте калибратор отработает заново.
 * @return ESP_OK при успехе (или если ключа не было).
 */
esp_err_t pid_calibrator_reset(void);

#ifdef __cplusplus
}
#endif