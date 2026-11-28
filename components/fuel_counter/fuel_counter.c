// /home/mrak/projects/ESP-IDF/esp-router2/components/fuel_counter/fuel_counter.c
#include "fuel_counter.h"

#include <inttypes.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "telemetry.h"
#include "calibration.h"

static const char* TAG = "FUEL_COUNTER";

static const char* NVS_NAMESPACE = "counters";
static const char* NVS_KEY_FUEL  = "fuel_ml";
static const char* NVS_KEY_DIST  = "dist_m";

// Интервалы
#define MIN_DT_MS            100     // меньше — пропускаем такт
#define MAX_DT_MS            5000    // больше — данные устарели, пропускаем
#define STALE_DATA_MS        5000    // нет ответа ELM дольше — не интегрируем
#define NVS_SAVE_INTERVAL_MS 60000   // сохраняем раз в 60 сек

// Коэффициент MAF -> LPH (из старой прошивки, проверен годом)
#define MAF_TO_LPH  0.32653

// Постоянная времени скользящего окна л/100 (секунды).
// Окно обновляется только когда есть движение (delta_dist > порог).
#define L100_WINDOW_TAU_SEC  300.0

// Минимальная дельта расстояния за такт, чтобы обновлять окно.
// 0.01 м за такт при 50 мс = 0.2 м/с = 0.72 км/ч. Защита от деления на ноль.
#define L100_MIN_DELTA_M     0.01

// Внутреннее состояние (double для накопления без потери точности)
static double   s_fuel_consumed_ml = 0.0;
static double   s_distance_m       = 0.0;
static uint32_t s_last_process_ms  = 0;
static uint32_t s_last_nvs_save_ms = 0;

// Скользящее окно л/100 (экспоненциальное сглаживание)
static double   s_l100_window        = 0.0;
static bool     s_l100_window_inited = false;

// Монотонное время, мс
static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

// ---------------------------------------------------------------------------
// NVS
// ---------------------------------------------------------------------------

static void load_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "NVS namespace '%s' not found, starting from zero", NVS_NAMESPACE);
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return;
    }

    uint64_t fuel_ml = 0;
    uint64_t dist_m  = 0;

    if (nvs_get_u64(handle, NVS_KEY_FUEL, &fuel_ml) == ESP_OK) {
        s_fuel_consumed_ml = (double)fuel_ml;
        ESP_LOGI(TAG, "Loaded fuel_consumed_ml = %" PRIu64, fuel_ml);
    } else {
        ESP_LOGI(TAG, "No saved fuel_ml, starting from zero");
    }

    if (nvs_get_u64(handle, NVS_KEY_DIST, &dist_m) == ESP_OK) {
        s_distance_m = (double)dist_m;
        ESP_LOGI(TAG, "Loaded distance_m = %" PRIu64, dist_m);
    } else {
        ESP_LOGI(TAG, "No saved dist_m, starting from zero");
    }

    nvs_close(handle);
}

static void save_to_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open for save failed: %s", esp_err_to_name(err));
        return;
    }

    uint64_t fuel_ml = (uint64_t)s_fuel_consumed_ml;
    uint64_t dist_m  = (uint64_t)s_distance_m;

    err = nvs_set_u64(handle, NVS_KEY_FUEL, fuel_ml);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_set_u64(fuel_ml) failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return;
    }

    err = nvs_set_u64(handle, NVS_KEY_DIST, dist_m);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_set_u64(dist_m) failed: %s", esp_err_to_name(err));
        nvs_close(handle);
        return;
    }

    err = nvs_commit(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_commit failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Saved to NVS: fuel=%" PRIu64 " ml, dist=%" PRIu64 " m",
                 fuel_ml, dist_m);
    }

    nvs_close(handle);
}

// ---------------------------------------------------------------------------
// Публичный API
// ---------------------------------------------------------------------------

esp_err_t fuel_counter_begin(void) {
    load_from_nvs();
    s_last_process_ms  = now_ms();
    s_last_nvs_save_ms = s_last_process_ms;
    ESP_LOGI(TAG, "Initialized: fuel=%.1f ml, dist=%.1f m",
             s_fuel_consumed_ml, s_distance_m);
    return ESP_OK;
}

void fuel_counter_process(void) {
    uint32_t now = now_ms();

    if (s_last_process_ms == 0) {
        s_last_process_ms = now;
        return;
    }

    uint32_t dt_ms = now - s_last_process_ms;

    if (dt_ms < MIN_DT_MS) return;

    if (dt_ms > MAX_DT_MS) {
        ESP_LOGW(TAG, "dt=%" PRIu32 " ms too large, skipping integration", dt_ms);
        s_last_process_ms = now;
        return;
    }

    s_last_process_ms = now;
    double dt_sec = (double)dt_ms / 1000.0;

    // Коэффициенты калибровки (читаются каждый такт — могут меняться на лету)
    double k_fuel = (double)calibration_get_fuel();
    double k_dist = (double)calibration_get_distance();

    // Читаем телеметрию под мьютексом
    bool     valid_rpm;
    uint16_t rpm;
    bool     valid_maf;
    float    maf_gs;
    bool     valid_speed;
    uint8_t  speed_kmh;
    uint32_t last_elm_ms;

    if (!telemetry_lock(10)) return;
    {
        telemetry_t* t = telemetry_get();
        valid_rpm   = t->valid_rpm;
        rpm         = t->rpm;
        valid_maf   = t->valid_maf;
        maf_gs      = t->maf_gs;
        valid_speed = t->valid_speed;
        speed_kmh   = t->speed_kmh;
        last_elm_ms = t->last_elm_response_ms;
    }
    telemetry_unlock();

    bool stale = (now - last_elm_ms) > STALE_DATA_MS;

    // ---- Интеграция за такт (с калибровкой) ----
    double delta_fuel_ml = 0.0;
    double delta_dist_m  = 0.0;

    // Топливо: только если rpm > 0 и maf > 0 (двигатель работает)
    if (!stale && valid_rpm && rpm > 0 && valid_maf && maf_gs > 0.0f) {
        double lph        = (double)maf_gs * MAF_TO_LPH;
        double ml_per_sec = lph * 1000.0 / 3600.0;
        delta_fuel_ml     = ml_per_sec * dt_sec * k_fuel;
        s_fuel_consumed_ml += delta_fuel_ml;
    }

    // Пробег: только если speed > 0
    if (!stale && valid_speed && speed_kmh > 0) {
        double m_per_sec = (double)speed_kmh / 3.6;
        delta_dist_m     = m_per_sec * dt_sec * k_dist;
        s_distance_m    += delta_dist_m;
    }

    // ---- Мгновенный л/ч (из MAF, с калибровкой) ----
    bool     valid_rate = false;
    float    rate_lph   = 0.0f;
    if (!stale && valid_maf && maf_gs > 0.0f) {
        rate_lph   = (float)((double)maf_gs * MAF_TO_LPH * k_fuel);
        valid_rate = true;
    }

    // ---- Окно л/100 (экспоненциальное сглаживание, только при движении) ----
    if (delta_dist_m > L100_MIN_DELTA_M && dt_sec > 0.0) {
        double instant_l100 = (delta_fuel_ml / delta_dist_m) * 100.0;

        if (!s_l100_window_inited) {
            s_l100_window = instant_l100;
            s_l100_window_inited = true;
        } else {
            double alpha = 1.0 - (dt_sec / L100_WINDOW_TAU_SEC);
            if (alpha < 0.0) alpha = 0.0;
            if (alpha > 1.0) alpha = 1.0;
            s_l100_window = s_l100_window * alpha + instant_l100 * (1.0 - alpha);
        }
    }

    // ---- Эталон л/100 (за всю жизнь модуля) ----
    bool     valid_l100_avg = false;
    float    l100_avg       = 0.0f;
    if (s_distance_m > 0.0) {
        l100_avg = (float)((s_fuel_consumed_ml / s_distance_m) * 100.0);
        valid_l100_avg = true;
    }

    // ---- Публикация в telemetry_t ----
    if (telemetry_lock(10)) {
        telemetry_t* t = telemetry_get();
        t->fuel_consumed_ml = (uint64_t)s_fuel_consumed_ml;
        t->distance_m       = (uint64_t)s_distance_m;

        if (valid_rate) {
            t->fuel_rate_lph = rate_lph;
            t->valid_fuel_rate_lph = true;
        }

        if (s_l100_window_inited) {
            t->fuel_l100_window = (float)s_l100_window;
            t->valid_fuel_l100_window = true;
        }

        if (valid_l100_avg) {
            t->fuel_l100_avg = l100_avg;
            t->valid_fuel_l100_avg = true;
        }

        telemetry_unlock();
    }

    // ---- NVS раз в 60 сек ----
    if ((now - s_last_nvs_save_ms) >= NVS_SAVE_INTERVAL_MS) {
        s_last_nvs_save_ms = now;
        save_to_nvs();
    }
}

void fuel_counter_force_save(void) {
    ESP_LOGI(TAG, "Force save requested");
    save_to_nvs();
    s_last_nvs_save_ms = now_ms();
}