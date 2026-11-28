// /home/mrak/projects/ESP-IDF/esp-router2/components/data_engine/include/telemetry.h
#pragma once

#include <stdint.h>
#include <stdbool.h>

/**
 * Единая структура телеметрии ESP-роутера.
 *
 * Пишут:
 *   - data_engine   — сырые PID'ы (rpm, speed, coolant, voltage, maf);
 *   - fuel_counter  — монотонные счётчики + производный расход;
 *   - gear_detector — передача АКПП (gear, gear_confidence);
 *   - sensors       — температура/влажность/стекло/конденсат.
 * Читают:
 *   - udp_core      — для пакета 0xAA;
 *   - web_server    — для /api/telemetry;
 *   - fuel_counter  — rpm, speed, maf для интеграции;
 *   - gear_detector — rpm, speed для детекции передачи.
 *
 * Доступ — только под telemetry_lock() / telemetry_unlock().
 *
 * Правило valid_*: поле валидно, если было хотя бы одно успешное обновление
 * (включая ноль). valid_* = false означает "данных ещё не было".
 * В стриме 0xAA "нет данных" кодируется сентинелом, а не valid_*.
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // ----- Сырые данные от OBD (пишет data_engine) -----
    bool     valid_rpm;
    uint16_t rpm;

    bool     valid_speed;
    uint8_t  speed_kmh;

    bool     valid_coolant;
    int8_t   coolant_c;

    bool     valid_voltage;
    float    voltage_v;

    bool     valid_maf;
    float    maf_gs;

    // ----- Монотонные счётчики (пишет fuel_counter) -----
    uint64_t fuel_consumed_ml;
    uint64_t distance_m;

    // ----- Производный расход (пишет fuel_counter) -----
    // fuel_rate_lph:      мгновенный, л/ч (maf * MAF_TO_LPH)
    // fuel_l100_window:   л/100км, экспоненциальное сглаживание ~5 мин
    // fuel_l100_avg:      л/100км, среднее за всю жизнь модуля
    // Все три — informational, логика на них не завязана.
    bool     valid_fuel_rate_lph;
    float    fuel_rate_lph;

    bool     valid_fuel_l100_window;
    float    fuel_l100_window;

    bool     valid_fuel_l100_avg;
    float    fuel_l100_avg;

    // ----- Передача АКПП (пишет gear_detector) -----
    // gear: 0 (N/P), 1..4. При движении (speed > 0) ноль запрещён.
    // gear_confidence: 0..100, индикатор режима (90/60/40/20), не гарантия.
    bool     valid_gear;
    uint8_t  gear;
    uint8_t  gear_confidence;

    // ----- Датчики (пишет sensors) -----
    // Нет датчика / нет данных -> valid_* = false, в стрим уходит сентинел.
    bool     valid_temp_cabin;
    int8_t   temp_cabin_c;

    bool     valid_hum_cabin;
    uint8_t  hum_cabin_pct;

    bool     valid_temp_outside;
    int8_t   temp_outside_c;

    bool     valid_hum_outside;
    uint8_t  hum_outside_pct;

    bool     valid_temp_glass;
    int8_t   temp_glass_c;

    // Флаг конденсата на стекле (гистерезис ±1 °C вокруг точки росы).
    bool     valid_condensation;
    bool     condensation;

    // ----- Статус связи -----
    bool     elm_connected;
    bool     obd_responsive;
    uint32_t last_elm_response_ms;
    uint32_t last_obd_response_ms;

    // ----- Режим -----
    bool     emulation_mode;
} telemetry_t;

void telemetry_init(void);
bool telemetry_lock(uint32_t timeout_ms);
void telemetry_unlock(void);
telemetry_t* telemetry_get(void);

#ifdef __cplusplus
}
#endif