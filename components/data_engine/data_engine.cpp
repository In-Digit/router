// /home/mrak/projects/ESP-IDF/esp-router2/components/data_engine/data_engine.cpp
#include "data_engine.h"

#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"

#include "obd_engine.h"
#include "pid_calibrator.h"

static const char* TAG = "DATA_ENGINE";

#define PID_COUNT 5

#define STALE_THRESHOLD_MS  35000
#define TELEMETRY_LOCK_TIMEOUT_MS  50
#define OBD_RESPONSIVE_TIMEOUT_MS  5000

#define FAST_PID_TARGET_FLOOR_MS   150

#define FIXED_COOLANT_MS   5000
#define FIXED_ATRV_MS      7000

static void update_maf(telemetry_t* data, float value);
static void update_speed(telemetry_t* data, float value);
static void update_rpm(telemetry_t* data, float value);
static void update_coolant(telemetry_t* data, float value);
static void update_voltage(telemetry_t* data, float value);

static pid_record_t s_pids[PID_COUNT];
static OBDEngine* s_obd = nullptr;

esp_err_t data_engine_begin(OBDEngine* obd) {
    s_obd = obd;
    if (s_obd == nullptr) {
        ESP_LOGE(TAG, "obd_engine is NULL");
        return ESP_FAIL;
    }

    const pid_timings_t* timings = pid_calibrator_get();
    if (timings == nullptr) {
        ESP_LOGE(TAG, "pid_calibrator_get returned NULL");
        return ESP_FAIL;
    }

    // Исходные значения из калибратора
    uint16_t cal_maf     = timings->maf_ms;
    uint16_t cal_speed   = timings->speed_ms;
    uint16_t cal_rpm     = timings->rpm_ms;

    // Применяем пол 150 для быстрых PID
    uint16_t maf_target   = (cal_maf   < FAST_PID_TARGET_FLOOR_MS) ? FAST_PID_TARGET_FLOOR_MS : cal_maf;
    uint16_t speed_target = (cal_speed < FAST_PID_TARGET_FLOOR_MS) ? FAST_PID_TARGET_FLOOR_MS : cal_speed;
    uint16_t rpm_target   = (cal_rpm   < FAST_PID_TARGET_FLOOR_MS) ? FAST_PID_TARGET_FLOOR_MS : cal_rpm;

    // Coolant/ATRV всегда фиксированные
    uint16_t coolant_target = FIXED_COOLANT_MS;
    uint16_t atrv_target    = FIXED_ATRV_MS;

    s_pids[0] = {"0110", maf_target,     1, 0, update_maf};
    s_pids[1] = {"010D", speed_target,   1, 0, update_speed};
    s_pids[2] = {"010C", rpm_target,     1, 0, update_rpm};
    s_pids[3] = {"0105", coolant_target, 4, 0, update_coolant};
    s_pids[4] = {"ATRV", atrv_target,    4, 0, update_voltage};

    ESP_LOGI(TAG, "PID queue initialized (%d PIDs)", PID_COUNT);

    // Таблица: что было в калибраторе -> что попало в очередь
    ESP_LOGI(TAG, "============================================================");
    ESP_LOGI(TAG, "  PID     | From calibrator | In queue | Note");
    ESP_LOGI(TAG, "----------+-----------------+----------+--------------------");
    ESP_LOGI(TAG, "  MAF     | %6u ms       | %6u ms  | %s",
             (unsigned)cal_maf, (unsigned)maf_target,
             (cal_maf < FAST_PID_TARGET_FLOOR_MS) ? "floor 150" : "");
    ESP_LOGI(TAG, "  Speed   | %6u ms       | %6u ms  | %s",
             (unsigned)cal_speed, (unsigned)speed_target,
             (cal_speed < FAST_PID_TARGET_FLOOR_MS) ? "floor 150" : "");
    ESP_LOGI(TAG, "  RPM     | %6u ms       | %6u ms  | %s",
             (unsigned)cal_rpm, (unsigned)rpm_target,
             (cal_rpm < FAST_PID_TARGET_FLOOR_MS) ? "floor 150" : "");
    ESP_LOGI(TAG, "  Coolant |   (fixed)       | %6u ms  | not calibrated",
             (unsigned)coolant_target);
    ESP_LOGI(TAG, "  ATRV    |   (fixed)       | %6u ms  | not calibrated",
             (unsigned)atrv_target);
    ESP_LOGI(TAG, "============================================================");

    return ESP_OK;
}

static uint32_t now_ms(void) {
    return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
}

void data_engine_process(void) {
    if (s_obd == nullptr || !s_obd->isConnected()) return;

    uint32_t now = now_ms();

    uint32_t last_elm = 0;
    uint32_t last_obd = 0;
    if (telemetry_lock(TELEMETRY_LOCK_TIMEOUT_MS)) {
        last_elm = telemetry_get()->last_elm_response_ms;
        last_obd = telemetry_get()->last_obd_response_ms;
        telemetry_unlock();
    } else {
        ESP_LOGW(TAG, "stale check: telemetry_lock timeout");
    }

    if (last_elm != 0 && (now - last_elm) > STALE_THRESHOLD_MS) {
        ESP_LOGW(TAG, "ELM stale (last response %lu ms ago), disconnecting",
                 (unsigned long)(now - last_elm));
        s_obd->disconnect();
        return;
    }

    if (last_obd != 0 && (now - last_obd) > OBD_RESPONSIVE_TIMEOUT_MS) {
        if (telemetry_lock(TELEMETRY_LOCK_TIMEOUT_MS)) {
            telemetry_t* t = telemetry_get();
            if (t->obd_responsive) {
                t->obd_responsive = false;
                ESP_LOGI(TAG, "ECU not responding for %lu ms, obd_responsive=false",
                         (unsigned long)(now - last_obd));
            }
            telemetry_unlock();
        }
    }

    int selected_idx = -1;
    uint32_t max_elapsed = 0;
    for (int i = 0; i < PID_COUNT; i++) {
        uint32_t elapsed = now - s_pids[i].last_request_ms;
        if (elapsed >= s_pids[i].interval_ms) {
            if (elapsed > max_elapsed) {
                max_elapsed = elapsed;
                selected_idx = i;
            }
        }
    }

    if (selected_idx == -1) return;

    unsigned long elapsed_ms = 0;
    bool success = false;
    float value = s_obd->readPIDWithTime(s_pids[selected_idx].command,
                                          elapsed_ms, success);

    if (!success) return;

    s_pids[selected_idx].last_request_ms = now;

    bool is_atrv = (strcmp(s_pids[selected_idx].command, "ATRV") == 0);
    if (is_atrv) {
        ESP_LOGI(TAG, "ATRV: value=%.2f success=%d elapsed=%lu ms",
                 value, success ? 1 : 0, elapsed_ms);
    }

    if (telemetry_lock(TELEMETRY_LOCK_TIMEOUT_MS)) {
        telemetry_t* t = telemetry_get();

        if (is_atrv) {
            if (value >= 8.0f && value <= 16.0f) {
                s_pids[selected_idx].update_telemetry(t, value);
                t->last_elm_response_ms = now;
            } else {
                ESP_LOGW(TAG, "ATRV out of range: %.2f (ignored)", value);
            }
        } else {
            s_pids[selected_idx].update_telemetry(t, value);
            t->last_elm_response_ms = now;
            t->last_obd_response_ms = now;
            t->obd_responsive = true;
        }

        telemetry_unlock();
    } else {
        ESP_LOGW(TAG, "telemetry_lock timeout for %s (value lost)",
                 s_pids[selected_idx].command);
    }
}

static void update_maf(telemetry_t* data, float value) {
    if (!data->valid_maf || data->maf_gs != value) {
        data->maf_gs = value;
        data->valid_maf = true;
    }
}

static void update_speed(telemetry_t* data, float value) {
    uint8_t speed = static_cast<uint8_t>(value + 0.5f);
    if (!data->valid_speed || data->speed_kmh != speed) {
        data->speed_kmh = speed;
        data->valid_speed = true;
    }
}

static void update_rpm(telemetry_t* data, float value) {
    uint16_t rpm = static_cast<uint16_t>(value + 0.5f);
    if (!data->valid_rpm || data->rpm != rpm) {
        data->rpm = rpm;
        data->valid_rpm = true;
    }
}

static void update_coolant(telemetry_t* data, float value) {
    int8_t temp = static_cast<int8_t>(value + 0.5f);
    if (!data->valid_coolant || data->coolant_c != temp) {
        data->coolant_c = temp;
        data->valid_coolant = true;
    }
}

static void update_voltage(telemetry_t* data, float value) {
    if (!data->valid_voltage || data->voltage_v != value) {
        data->voltage_v = value;
        data->valid_voltage = true;
    }
}