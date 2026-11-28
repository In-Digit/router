// /home/mrak/projects/ESP-IDF/esp-router2/components/calibration/calibration.c
#include "calibration.h"

#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "telemetry.h"

static const char* TAG = "CALIBRATION";

static const char* NVS_NAMESPACE = "calibration";
static const char* NVS_KEY_DATA  = "calib_data";
static const uint8_t CALIB_SCHEMA_VERSION = 1;

// Метров в статутной миле (точно)
static const double METERS_PER_MILE = 1609.344;

// Флаги наличия базы
#define FLAG_ODO_BASE_SET   (1u << 0)
#define FLAG_FUEL_BASE_SET  (1u << 1)
#define FLAG_TIRE_BASE_SET  (1u << 2)

// Внутреннее состояние
static float    s_k_fuel = 1.0f;
static float    s_k_odo  = 1.0f;
static float    s_k_tire = 1.0f;

static uint64_t s_odo_base_m   = 0;
static uint64_t s_fuel_base_ml = 0;
static uint64_t s_tire_base_m  = 0;

static uint8_t  s_flags = 0;

// Мьютекс для защиты при записи (чтение float из RAM — атомарно на практике)
static SemaphoreHandle_t s_mutex = NULL;

// ---------------------------------------------------------------------------
// NVS
// ---------------------------------------------------------------------------

// Формат blob: [version:1][k_fuel:f32][k_odo:f32][k_tire:f32]
//              [odo_base:u64][fuel_base:u64][tire_base:u64][flags:1]
// = 1 + 4 + 4 + 4 + 8 + 8 + 8 + 1 = 38 байт

static void serialize(uint8_t* blob) {
    size_t pos = 0;
    blob[pos++] = CALIB_SCHEMA_VERSION;

    memcpy(&blob[pos], &s_k_fuel, 4); pos += 4;
    memcpy(&blob[pos], &s_k_odo, 4);  pos += 4;
    memcpy(&blob[pos], &s_k_tire, 4); pos += 4;

    memcpy(&blob[pos], &s_odo_base_m, 8);   pos += 8;
    memcpy(&blob[pos], &s_fuel_base_ml, 8); pos += 8;
    memcpy(&blob[pos], &s_tire_base_m, 8);  pos += 8;

    blob[pos++] = s_flags;
}

static bool deserialize(const uint8_t* blob, size_t len) {
    if (len != 38) return false;
    if (blob[0] != CALIB_SCHEMA_VERSION) {
        ESP_LOGW(TAG, "NVS schema v%u != v%u", (unsigned)blob[0],
                 (unsigned)CALIB_SCHEMA_VERSION);
        return false;
    }

    size_t pos = 1;
    memcpy(&s_k_fuel, &blob[pos], 4); pos += 4;
    memcpy(&s_k_odo, &blob[pos], 4);  pos += 4;
    memcpy(&s_k_tire, &blob[pos], 4); pos += 4;

    memcpy(&s_odo_base_m, &blob[pos], 8);   pos += 8;
    memcpy(&s_fuel_base_ml, &blob[pos], 8); pos += 8;
    memcpy(&s_tire_base_m, &blob[pos], 8);  pos += 8;

    s_flags = blob[pos];

    return true;
}

static void save_to_nvs(void) {
    uint8_t blob[38];
    serialize(blob);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open save failed: %s", esp_err_to_name(err));
        return;
    }
    err = nvs_set_blob(handle, NVS_KEY_DATA, blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "save failed: %s", esp_err_to_name(err));
    }
}

static bool load_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return false;
    }

    uint8_t blob[38];
    size_t blob_len = sizeof(blob);
    err = nvs_get_blob(handle, NVS_KEY_DATA, blob, &blob_len);
    nvs_close(handle);

    if (err != ESP_OK) return false;
    return deserialize(blob, blob_len);
}

// ---------------------------------------------------------------------------
// Публичный API
// ---------------------------------------------------------------------------

esp_err_t calibration_begin(void) {
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
    }

    if (load_from_nvs()) {
        ESP_LOGI(TAG, "Loaded: k_fuel=%.4f k_odo=%.4f k_tire=%.4f (flags=0x%02X)",
                 s_k_fuel, s_k_odo, s_k_tire, s_flags);
    } else {
        ESP_LOGI(TAG, "No saved calibration, using defaults (all 1.0)");
        s_k_fuel = 1.0f;
        s_k_odo = 1.0f;
        s_k_tire = 1.0f;
        s_odo_base_m = 0;
        s_fuel_base_ml = 0;
        s_tire_base_m = 0;
        s_flags = 0;
    }
    return ESP_OK;
}

float calibration_get_fuel(void)     { return s_k_fuel; }
float calibration_get_odo(void)      { return s_k_odo; }
float calibration_get_tire(void)     { return s_k_tire; }
float calibration_get_distance(void) { return s_k_odo * s_k_tire; }

// ---------------------------------------------------------------------------
// Снапшоты базы
// ---------------------------------------------------------------------------

static bool read_telemetry_counters(uint64_t* fuel_ml, uint64_t* dist_m) {
    if (!telemetry_lock(100)) {
        ESP_LOGW(TAG, "telemetry_lock timeout");
        return false;
    }
    telemetry_t* t = telemetry_get();
    *fuel_ml = t->fuel_consumed_ml;
    *dist_m  = t->distance_m;
    telemetry_unlock();
    return true;
}

esp_err_t calibration_snapshot_odo(void) {
    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_odo_base_m = dist_m;
    s_flags |= FLAG_ODO_BASE_SET;
    save_to_nvs();
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "Odo snapshot: base = %llu m", (unsigned long long)dist_m);
    return ESP_OK;
}

esp_err_t calibration_snapshot_fuel(void) {
    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_fuel_base_ml = fuel_ml;
    s_flags |= FLAG_FUEL_BASE_SET;
    save_to_nvs();
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "Fuel snapshot: base = %llu ml", (unsigned long long)fuel_ml);
    return ESP_OK;
}

esp_err_t calibration_snapshot_tire(void) {
    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_tire_base_m = dist_m;
    s_flags |= FLAG_TIRE_BASE_SET;
    save_to_nvs();
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "Tire snapshot: base = %llu m", (unsigned long long)dist_m);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Применение калибровки
// ---------------------------------------------------------------------------

esp_err_t calibration_apply_odo(float real_miles) {
    if (real_miles <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!(s_flags & FLAG_ODO_BASE_SET)) {
        ESP_LOGW(TAG, "apply_odo: no base snapshot");
        return ESP_ERR_INVALID_STATE;
    }

    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (dist_m <= s_odo_base_m) {
        ESP_LOGW(TAG, "apply_odo: measured distance = 0");
        return ESP_ERR_INVALID_STATE;
    }

    double measured_m = (double)(dist_m - s_odo_base_m);
    double real_m = (double)real_miles * METERS_PER_MILE;
    double factor = real_m / measured_m;

    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_k_odo *= (float)factor;
    // Снапшот обновляем: следующая калибровка начнётся от текущего момента
    s_odo_base_m = dist_m;
    save_to_nvs();
    float k = s_k_odo;
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "apply_odo: real=%.3f mi (%.1f m) measured=%.1f m factor=%.4f -> k_odo=%.4f",
             real_miles, real_m, measured_m, factor, k);
    return ESP_OK;
}

esp_err_t calibration_apply_fuel(float real_liters) {
    if (real_liters <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!(s_flags & FLAG_FUEL_BASE_SET)) {
        ESP_LOGW(TAG, "apply_fuel: no base snapshot");
        return ESP_ERR_INVALID_STATE;
    }

    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (fuel_ml <= s_fuel_base_ml) {
        ESP_LOGW(TAG, "apply_fuel: measured fuel = 0");
        return ESP_ERR_INVALID_STATE;
    }

    double measured_ml = (double)(fuel_ml - s_fuel_base_ml);
    double real_ml = (double)real_liters * 1000.0;
    double factor = real_ml / measured_ml;

    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_k_fuel *= (float)factor;
    s_fuel_base_ml = fuel_ml;
    save_to_nvs();
    float k = s_k_fuel;
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "apply_fuel: real=%.3f L (%.0f ml) measured=%.0f ml factor=%.4f -> k_fuel=%.4f",
             real_liters, real_ml, measured_ml, factor, k);
    return ESP_OK;
}

esp_err_t calibration_apply_tire(float gps_km) {
    if (gps_km <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!(s_flags & FLAG_TIRE_BASE_SET)) {
        ESP_LOGW(TAG, "apply_tire: no base snapshot");
        return ESP_ERR_INVALID_STATE;
    }

    uint64_t fuel_ml, dist_m;
    if (!read_telemetry_counters(&fuel_ml, &dist_m)) {
        return ESP_ERR_TIMEOUT;
    }
    if (dist_m <= s_tire_base_m) {
        ESP_LOGW(TAG, "apply_tire: measured distance = 0");
        return ESP_ERR_INVALID_STATE;
    }

    double measured_m = (double)(dist_m - s_tire_base_m);
    double real_m = (double)gps_km * 1000.0;
    double factor = real_m / measured_m;

    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_k_tire *= (float)factor;
    s_tire_base_m = dist_m;
    save_to_nvs();
    float k = s_k_tire;
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "apply_tire: real=%.3f km (%.0f m) measured=%.0f m factor=%.4f -> k_tire=%.4f",
             gps_km, real_m, measured_m, factor, k);
    return ESP_OK;
}

esp_err_t calibration_reset(void) {
    if (s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    s_k_fuel = 1.0f;
    s_k_odo = 1.0f;
    s_k_tire = 1.0f;
    save_to_nvs();
    if (s_mutex) xSemaphoreGive(s_mutex);

    ESP_LOGW(TAG, "Calibration reset to 1.0");
    return ESP_OK;
}