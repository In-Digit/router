// /home/mrak/projects/ESP-IDF/esp-router2/components/gear_detector/gear_detector.c
#include "gear_detector.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "telemetry.h"

static const char* TAG = "GEAR";

// ---------------------------------------------------------------------------
// Константы 4F27E (Ford Focus 2001, 2.0 AT)
// nominal = передаточное_число * главная_пара * k
// Значения проверены на реальной машине.
// ---------------------------------------------------------------------------
static const float GEAR_NOMINAL[5] = {
    0.0f,      // gear 0 (N/P) — не используется
    95.88f,    // 1-я
    51.00f,    // 2-я
    34.05f,    // 3-я
    24.72f     // 4-я
};

// Диапазон d = ratio / nominal для 1-2 передач (гидротрансформатор, плавает)
static const float D_12_MIN = 0.95f;
static const float D_12_MAX = 1.60f;

// Диапазон d для 3-4 передач (lockup, жёсткая связь)
static const float D_34_MIN = 0.85f;
static const float D_34_MAX = 1.15f;

// Гистерезис: кандидат должен удержаться 2 сек, чтобы стать текущей передачей
static const uint32_t GEAR_HYSTERESIS_MS = 2000;

// Порог скорости: ниже — 1-я без расчёта (проскальзывание)
static const uint8_t SPEED_LOW_KMH = 10;

// Порог скорости: ниже — gear = 0 (N/P)
// (speed == 0, валидный)

// Практические диапазоны для режима 3 (догадка по скорости).
// Отражают характер 4F27E: долго 1-я, кратко 2-я, 40-70 — 3-я, выше — 4-я.
static const uint8_t GUESS_GEAR_1_MAX_KMH = 20;   // до 20 -> 1
static const uint8_t GUESS_GEAR_2_MAX_KMH = 40;   // 20-40 -> 2
static const uint8_t GUESS_GEAR_3_MAX_KMH = 70;   // 40-70 -> 3
// выше 70 -> 4

// Confidence (0..100)
static const uint8_t CONF_DETECTED = 90;
static const uint8_t CONF_HOLD     = 60;
static const uint8_t CONF_GUESS    = 40;
static const uint8_t CONF_UNKNOWN  = 20;
static const uint8_t CONF_ZERO     = 100;

// ---------------------------------------------------------------------------
// Состояние
// ---------------------------------------------------------------------------
static uint8_t  s_current_gear = 0;       // текущая подтверждённая передача
static uint8_t  s_candidate_gear = 0;     // кандидат на смену
static uint32_t s_candidate_since_ms = 0; // когда кандидат появился
static bool     s_initialized = false;

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

// ---------------------------------------------------------------------------
// Режим 1: нормальное детектирование по ratio
// Возвращает gear (1..4) или 0, если кандидата нет.
// confidence заполняется.
// ---------------------------------------------------------------------------
static uint8_t detect_by_ratio(float rpm, float speed, uint8_t* confidence) {
    if (speed <= 0.0f || rpm <= 0.0f) {
        return 0;
    }
    float ratio = rpm / speed;

    uint8_t best_gear = 0;
    float best_error = 1.0f;   // меньше — лучше

    for (uint8_t g = 1; g <= 4; g++) {
        float nominal = GEAR_NOMINAL[g];
        if (nominal <= 0.0f) continue;

        float d = ratio / nominal;
        float d_min = (g <= 2) ? D_12_MIN : D_34_MIN;
        float d_max = (g <= 2) ? D_12_MAX : D_34_MAX;

        if (d < d_min || d > d_max) continue;

        // Центр диапазона: для 1-2 = 1.20, для 3-4 = 1.0
        float center = (g <= 2) ? ((D_12_MIN + D_12_MAX) * 0.5f) : 1.0f;
        float error = fabsf(d - center);

        if (error < best_error) {
            best_error = error;
            best_gear = g;
        }
    }

    if (best_gear == 0) return 0;

    // Чем меньше error, тем выше confidence.
    // Для 1-2 диапазон шире (0.65 в одну сторону), для 3-4 уже (0.15).
    float half_range = (best_gear <= 2)
        ? ((D_12_MAX - D_12_MIN) * 0.5f)
        : ((D_34_MAX - D_34_MIN) * 0.5f);
    if (half_range <= 0.0f) half_range = 1.0f;
    float quality = 1.0f - (best_error / half_range);
    if (quality < 0.0f) quality = 0.0f;
    if (quality > 1.0f) quality = 1.0f;

    *confidence = (uint8_t)(quality * 100.0f);
    return best_gear;
}

// ---------------------------------------------------------------------------
// Режим 3: догадка по скорости (практические диапазоны 4F27E)
// ---------------------------------------------------------------------------
static uint8_t guess_by_speed(uint8_t speed) {
    if (speed <= GUESS_GEAR_1_MAX_KMH) return 1;
    if (speed <= GUESS_GEAR_2_MAX_KMH) return 2;
    if (speed <= GUESS_GEAR_3_MAX_KMH) return 3;
    return 4;
}

// ---------------------------------------------------------------------------
// Публичный API
// ---------------------------------------------------------------------------

esp_err_t gear_detector_begin(void) {
    s_current_gear = 0;
    s_candidate_gear = 0;
    s_candidate_since_ms = 0;
    s_initialized = true;
    ESP_LOGI(TAG, "Gear detector initialized (4F27E nominal: 95.88/51.00/34.05/24.72)");
    return ESP_OK;
}

void gear_detector_process(void) {
    if (!s_initialized) return;

    // Читаем входные данные под мьютексом
    bool valid_rpm;
    bool valid_speed;
    uint16_t rpm;
    uint8_t speed;

    if (!telemetry_lock(10)) return;
    {
        telemetry_t* t = telemetry_get();
        valid_rpm = t->valid_rpm;
        valid_speed = t->valid_speed;
        rpm = t->rpm;
        speed = t->speed_kmh;
    }
    telemetry_unlock();

    // Нет данных — не трогаем gear, снимаем valid_gear
    if (!valid_rpm || !valid_speed) {
        if (telemetry_lock(10)) {
            telemetry_t* t = telemetry_get();
            t->valid_gear = false;
            telemetry_unlock();
        }
        return;
    }

    uint32_t now = now_ms();
    uint8_t result_gear = 0;
    uint8_t result_confidence = CONF_UNKNOWN;

    // ---- speed == 0: N/P ----
    if (speed == 0) {
        s_current_gear = 0;
        s_candidate_gear = 0;
        result_gear = 0;
        result_confidence = CONF_ZERO;
    }
    // ---- 0 < speed <= 10: 1-я (проскальзывание, точный расчёт невозможен) ----
    else if (speed <= SPEED_LOW_KMH) {
        s_current_gear = 1;
        s_candidate_gear = 0;
        result_gear = 1;
        result_confidence = CONF_ZERO;
    }
    // ---- speed > 10: три режима ----
    else {
        uint8_t detect_conf = 0;
        uint8_t detected = detect_by_ratio((float)rpm, (float)speed, &detect_conf);

        if (detected != 0) {
            // Режим 1: есть кандидат по ratio
            if (detected == s_current_gear) {
                // Совпал с текущей — подтверждаем
                s_candidate_gear = 0;
                result_gear = detected;
                result_confidence = detect_conf > CONF_DETECTED
                                    ? detect_conf : CONF_DETECTED;
            } else {
                // Новый кандидат — гистерезис
                if (s_candidate_gear != detected) {
                    s_candidate_gear = detected;
                    s_candidate_since_ms = now;
                } else if ((now - s_candidate_since_ms) >= GEAR_HYSTERESIS_MS) {
                    // Кандидат удержался 2 сек — применяем
                    s_current_gear = detected;
                    s_candidate_gear = 0;
                }
                // Пока гистерезис не истёк — держим текущую (удержание)
                result_gear = s_current_gear;
                result_confidence = CONF_HOLD;
            }
        } else {
            // Режим 2: кандидата нет — удержание last_known_gear
            if (s_current_gear >= 1 && s_current_gear <= 4) {
                result_gear = s_current_gear;
                result_confidence = CONF_HOLD;
            } else {
                // Режим 3: last_known нет — догадка по скорости
                result_gear = guess_by_speed(speed);
                result_confidence = CONF_GUESS;
            }
            s_candidate_gear = 0;
        }

        // Ноль при движении запрещён
        if (result_gear == 0) {
            result_gear = 1;
            result_confidence = CONF_UNKNOWN;
        }
    }

    // Пишем результат
    if (telemetry_lock(10)) {
        telemetry_t* t = telemetry_get();
        if (!t->valid_gear ||
            t->gear != result_gear ||
            t->gear_confidence != result_confidence) {
            t->gear = result_gear;
            t->gear_confidence = result_confidence;
            t->valid_gear = true;
            // Логируем смену передачи (не каждый такт)
            static uint8_t last_logged_gear = 255;
            if (result_gear != last_logged_gear) {
                ESP_LOGI(TAG, "gear %u -> %u (conf=%u, speed=%u, rpm=%u)",
                         last_logged_gear == 255 ? 0 : last_logged_gear,
                         result_gear, result_confidence, speed, rpm);
                last_logged_gear = result_gear;
            }
        }
        telemetry_unlock();
    }
}