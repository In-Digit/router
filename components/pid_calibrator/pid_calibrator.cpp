// /home/mrak/projects/ESP-IDF/esp-router2/components/pid_calibrator/pid_calibrator.cpp
#include "pid_calibrator.h"

#include <cstring>
#include <cstdlib>
#include <algorithm>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "obd_engine.h"

static const char* TAG = "PID_CAL";

static const char* NVS_NAMESPACE = "calibration";
static const char* NVS_KEY_TIMINGS = "pid_timings";
static const uint8_t TIMINGS_SCHEMA_VERSION = 1;

static const char* PID_COMMANDS[3] = {"0110", "010D", "010C"};
static const char* PID_NAMES[3]    = {"MAF",  "Speed", "RPM"};
static const int PID_CALIBRATED_COUNT = 3;

static const int CALIBRATION_ROUNDS = 100;
static const int WARMUP_ROUNDS = 1;

static const uint16_t CALIBRATION_MARGIN_MS = 5;
static const uint16_t OUTLIER_FACTOR = 3;
static const int MIN_VALID_SAMPLES = 5;

static const uint16_t FIXED_COOLANT_MS = 5000;
static const uint16_t FIXED_ATRV_MS    = 7000;

static const uint16_t DEFAULT_MAF_MS     = 300;
static const uint16_t DEFAULT_SPEED_MS   = 300;
static const uint16_t DEFAULT_RPM_MS     = 500;

static pid_timings_t s_timings;

static void log_timings_table(bool show_measured,
                              const uint16_t measured[3]) {
    ESP_LOGI(TAG, "============================================================");
    ESP_LOGI(TAG, "  PID     | Measured (+5ms) | In pid_timings_t | Note");
    ESP_LOGI(TAG, "----------+-----------------+------------------+------------");
    if (show_measured) {
        ESP_LOGI(TAG, "  MAF     | %6u ms       | %6u ms          |",
                 (unsigned)measured[0], (unsigned)s_timings.maf_ms);
        ESP_LOGI(TAG, "  Speed   | %6u ms       | %6u ms          |",
                 (unsigned)measured[1], (unsigned)s_timings.speed_ms);
        ESP_LOGI(TAG, "  RPM     | %6u ms       | %6u ms          |",
                 (unsigned)measured[2], (unsigned)s_timings.rpm_ms);
    } else {
        ESP_LOGI(TAG, "  MAF     |   (n/a)         | %6u ms          | from NVS",
                 (unsigned)s_timings.maf_ms);
        ESP_LOGI(TAG, "  Speed   |   (n/a)         | %6u ms          | from NVS",
                 (unsigned)s_timings.speed_ms);
        ESP_LOGI(TAG, "  RPM     |   (n/a)         | %6u ms          | from NVS",
                 (unsigned)s_timings.rpm_ms);
    }
    ESP_LOGI(TAG, "  Coolant |   (fixed)       | %6u ms          | not calibrated",
             (unsigned)s_timings.coolant_ms);
    ESP_LOGI(TAG, "  ATRV    |   (fixed)       | %6u ms          | not calibrated",
             (unsigned)s_timings.atrv_ms);
    ESP_LOGI(TAG, "============================================================");
}

static void set_defaults(void) {
    s_timings.maf_ms     = DEFAULT_MAF_MS;
    s_timings.speed_ms   = DEFAULT_SPEED_MS;
    s_timings.rpm_ms     = DEFAULT_RPM_MS;
    s_timings.coolant_ms = FIXED_COOLANT_MS;
    s_timings.atrv_ms    = FIXED_ATRV_MS;
    ESP_LOGI(TAG, "Using DEFAULT timings (calibration not available)");
    log_timings_table(false, nullptr);
}

static bool load_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return false;
    }

    uint8_t blob[11];
    size_t blob_len = sizeof(blob);
    err = nvs_get_blob(handle, NVS_KEY_TIMINGS, blob, &blob_len);
    nvs_close(handle);

    if (err != ESP_OK || blob_len != sizeof(blob)) {
        return false;
    }
    if (blob[0] != TIMINGS_SCHEMA_VERSION) {
        ESP_LOGW(TAG, "NVS timings schema v%u != v%u, recalibrate",
                 (unsigned)blob[0], (unsigned)TIMINGS_SCHEMA_VERSION);
        return false;
    }

    s_timings.maf_ms     = (uint16_t)(blob[1] | (blob[2] << 8));
    s_timings.speed_ms   = (uint16_t)(blob[3] | (blob[4] << 8));
    s_timings.rpm_ms     = (uint16_t)(blob[5] | (blob[6] << 8));
    s_timings.coolant_ms = FIXED_COOLANT_MS;
    s_timings.atrv_ms    = FIXED_ATRV_MS;

    ESP_LOGI(TAG, "Loaded timings from NVS");
    log_timings_table(false, nullptr);
    return true;
}

static void save_to_nvs(void) {
    uint8_t blob[11];
    blob[0]  = TIMINGS_SCHEMA_VERSION;
    blob[1]  = (uint8_t)(s_timings.maf_ms & 0xFF);
    blob[2]  = (uint8_t)((s_timings.maf_ms >> 8) & 0xFF);
    blob[3]  = (uint8_t)(s_timings.speed_ms & 0xFF);
    blob[4]  = (uint8_t)((s_timings.speed_ms >> 8) & 0xFF);
    blob[5]  = (uint8_t)(s_timings.rpm_ms & 0xFF);
    blob[6]  = (uint8_t)((s_timings.rpm_ms >> 8) & 0xFF);
    blob[7]  = (uint8_t)(s_timings.coolant_ms & 0xFF);
    blob[8]  = (uint8_t)((s_timings.coolant_ms >> 8) & 0xFF);
    blob[9]  = (uint8_t)(s_timings.atrv_ms & 0xFF);
    blob[10] = (uint8_t)((s_timings.atrv_ms >> 8) & 0xFF);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open for save failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_blob(handle, NVS_KEY_TIMINGS, blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Timings saved to NVS");
    } else {
        ESP_LOGW(TAG, "Timings save failed: %s", esp_err_to_name(err));
    }
}

static int cmp_u16(const void* a, const void* b) {
    uint16_t va = *(const uint16_t*)a;
    uint16_t vb = *(const uint16_t*)b;
    if (va < vb) return -1;
    if (va > vb) return 1;
    return 0;
}

static uint16_t robust_max(uint16_t* samples, int count) {
    uint16_t valid[100];
    int valid_count = 0;
    for (int i = 0; i < count && valid_count < 100; i++) {
        if (samples[i] > 0) {
            valid[valid_count++] = samples[i];
        }
    }
    if (valid_count < MIN_VALID_SAMPLES) {
        return 0;
    }

    uint16_t sorted[100];
    memcpy(sorted, valid, sizeof(uint16_t) * valid_count);
    qsort(sorted, valid_count, sizeof(uint16_t), cmp_u16);
    uint16_t median = sorted[valid_count / 2];

    uint16_t threshold = (uint16_t)(median * OUTLIER_FACTOR);
    uint16_t max_valid = 0;
    for (int i = 0; i < valid_count; i++) {
        if (valid[i] <= threshold && valid[i] > max_valid) {
            max_valid = valid[i];
        }
    }
    if (max_valid == 0) {
        max_valid = median;
    }

    return (uint16_t)(max_valid + CALIBRATION_MARGIN_MS);
}

static void warmup(OBDEngine* obd) {
    ESP_LOGI(TAG, "Warmup: %d pass over %d PIDs...", WARMUP_ROUNDS, PID_CALIBRATED_COUNT);
    for (int round = 0; round < WARMUP_ROUNDS; round++) {
        for (int i = 0; i < PID_CALIBRATED_COUNT; i++) {
            unsigned long elapsed = 0;
            bool success = false;
            obd->readPIDWithTime(PID_COMMANDS[i], elapsed, success);
            ESP_LOGI(TAG, "Warmup PID %-5s: elapsed=%lu ms success=%d",
                     PID_NAMES[i], elapsed, success ? 1 : 0);
        }
    }
}

static bool calibrate(OBDEngine* obd) {
    ESP_LOGI(TAG, "Calibration start: %d rounds x %d PIDs = %d measurements",
             CALIBRATION_ROUNDS, PID_CALIBRATED_COUNT,
             CALIBRATION_ROUNDS * PID_CALIBRATED_COUNT);

    static uint16_t samples[3][100];
    memset(samples, 0, sizeof(samples));

    TickType_t start = xTaskGetTickCount();

    for (int round = 0; round < CALIBRATION_ROUNDS; round++) {
        for (int i = 0; i < PID_CALIBRATED_COUNT; i++) {
            unsigned long elapsed = 0;
            bool success = false;
            obd->readPIDWithTime(PID_COMMANDS[i], elapsed, success);
            samples[i][round] = success ? (uint16_t)elapsed : 0;
        }
    }

    TickType_t elapsed_ticks = xTaskGetTickCount() - start;
    uint32_t elapsed_ms = elapsed_ticks * portTICK_PERIOD_MS;
    ESP_LOGI(TAG, "Calibration done in %lu ms", (unsigned long)elapsed_ms);

    uint16_t measured[3] = {0, 0, 0};
    bool all_ok = true;
    for (int i = 0; i < PID_CALIBRATED_COUNT; i++) {
        measured[i] = robust_max(samples[i], CALIBRATION_ROUNDS);
        if (measured[i] == 0) {
            all_ok = false;
            ESP_LOGW(TAG, "PID %-5s: too few valid samples, will use default",
                     PID_NAMES[i]);
        }
    }

    if (!all_ok) {
        return false;
    }

    s_timings.maf_ms     = measured[0];
    s_timings.speed_ms   = measured[1];
    s_timings.rpm_ms     = measured[2];
    s_timings.coolant_ms = FIXED_COOLANT_MS;
    s_timings.atrv_ms    = FIXED_ATRV_MS;

    ESP_LOGI(TAG, "Calibration result:");
    log_timings_table(true, measured);
    return true;
}

esp_err_t pid_calibrator_begin(OBDEngine* obd) {
    if (obd == nullptr) {
        ESP_LOGE(TAG, "obd is NULL, using defaults");
        set_defaults();
        return ESP_OK;
    }

    if (obd->isEmulationMode()) {
        ESP_LOGI(TAG, "Emulation mode: calibration skipped, using defaults");
        set_defaults();
        return ESP_OK;
    }

    if (load_from_nvs()) {
        return ESP_OK;
    }

    if (!obd->isConnected()) {
        ESP_LOGW(TAG, "ELM not connected, calibration skipped, using defaults");
        set_defaults();
        return ESP_OK;
    }

    warmup(obd);

    if (!calibrate(obd)) {
        ESP_LOGW(TAG, "Calibration failed, using defaults (not saved to NVS)");
        set_defaults();
        return ESP_OK;
    }

    save_to_nvs();
    return ESP_OK;
}

const pid_timings_t* pid_calibrator_get(void) {
    return &s_timings;
}

esp_err_t pid_calibrator_reset(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open for reset failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_erase_key(handle, NVS_KEY_TIMINGS);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGW(TAG, "PID timings erased from NVS, will recalibrate on next boot");
    } else {
        ESP_LOGE(TAG, "PID timings erase failed: %s", esp_err_to_name(err));
    }
    return err;
}