// /home/mrak/projects/ESP-IDF/esp-router2/components/sensors/sensors.c
#include "sensors.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "esp_adc/adc_oneshot.h"

#include "nvs.h"
#include "nvs_flash.h"

#include "telemetry.h"

static const char* TAG = "SENSORS";

#define NTC_GPIO              GPIO_NUM_34
#define H11_CABIN_GPIO        GPIO_NUM_25
#define H11_OUTSIDE_GPIO      GPIO_NUM_26

#define NTC_INTERVAL_MS       1000
#define CABIN_INTERVAL_MS     7000
#define OUTSIDE_INTERVAL_MS   600000
#define RECHECK_INTERVAL_MS   60000

#define NTC_BETA              3950.0f
#define NTC_R25_OHM           10000.0f
#define NTC_R_SERIES_OHM      10000.0f
#define NTC_T0_KELVIN         298.15f
#define NTC_VCC_MV            3300.0f
#define NTC_ADC_MAX           4095.0f
#define NTC_MV_MIN_VALID      50
#define NTC_MV_MAX_VALID      3250

#define RMT_RESOLUTION_HZ     1000000
#define RMT_SYMBOLS           64
#define H11_BIT_THRESHOLD_US  35

static const char* NVS_NAMESPACE = "sensors";
static const char* NVS_KEY_NTC    = "ntc_points";
static const char* NVS_KEY_CAB_OFF = "h11_cab_off";
static const char* NVS_KEY_OUT_OFF = "h11_out_off";
static const uint8_t SENSORS_SCHEMA_VERSION = 1;

typedef struct {
    bool     valid;
    uint16_t raw_mv;
    int16_t  real_c_x10;
} ntc_point_t;

static ntc_point_t    s_ntc_points[3];
static int            s_ntc_point_count = 0;

static int16_t        s_cabin_offset_x10 = 0;
static int16_t        s_outside_offset_x10 = 0;

static sensor_status_t s_ntc_status = SENSOR_STATUS_ABSENT;
static sensor_status_t s_cabin_status = SENSOR_STATUS_ABSENT;
static sensor_status_t s_outside_status = SENSOR_STATUS_ABSENT;

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static bool s_adc_inited = false;

static rmt_channel_handle_t s_cabin_rmt = NULL;
static rmt_channel_handle_t s_outside_rmt = NULL;
static QueueHandle_t s_cabin_queue = NULL;
static QueueHandle_t s_outside_queue = NULL;

static uint32_t s_last_ntc_ms = 0;
static uint32_t s_last_cabin_ms = 0;
static uint32_t s_last_outside_ms = 0;
static uint32_t s_last_recheck_ms = 0;

static bool s_cabin_absent_logged = false;
static bool s_outside_absent_logged = false;
static bool s_ntc_absent_logged = false;

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void nvs_save_ntc_points(void) {
    uint8_t blob[14];
    blob[0] = SENSORS_SCHEMA_VERSION;
    blob[1] = (uint8_t)s_ntc_point_count;
    size_t pos = 2;
    for (int i = 0; i < 3; i++) {
        blob[pos++] = (uint8_t)(s_ntc_points[i].raw_mv & 0xFF);
        blob[pos++] = (uint8_t)((s_ntc_points[i].raw_mv >> 8) & 0xFF);
        blob[pos++] = (uint8_t)(s_ntc_points[i].real_c_x10 & 0xFF);
        blob[pos++] = (uint8_t)((s_ntc_points[i].real_c_x10 >> 8) & 0xFF);
    }

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, NVS_KEY_NTC, blob, sizeof(blob)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void nvs_save_h11_offset(bool is_cabin) {
    int16_t off = is_cabin ? s_cabin_offset_x10 : s_outside_offset_x10;
    const char* key = is_cabin ? NVS_KEY_CAB_OFF : NVS_KEY_OUT_OFF;

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_i16(h, key, off) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void nvs_load_all(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "No sensors NVS namespace, defaults");
        return;
    }

    uint8_t blob[14];
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, NVS_KEY_NTC, blob, &len) == ESP_OK && len == 14) {
        if (blob[0] == SENSORS_SCHEMA_VERSION) {
            s_ntc_point_count = blob[1];
            if (s_ntc_point_count > 3) s_ntc_point_count = 3;
            size_t pos = 2;
            for (int i = 0; i < 3; i++) {
                s_ntc_points[i].raw_mv = (uint16_t)(blob[pos] | (blob[pos+1] << 8));
                pos += 2;
                s_ntc_points[i].real_c_x10 = (int16_t)(blob[pos] | (blob[pos+1] << 8));
                pos += 2;
            }
            ESP_LOGI(TAG, "Loaded %d NTC points from NVS", s_ntc_point_count);
        }
    }

    if (nvs_get_i16(h, NVS_KEY_CAB_OFF, &s_cabin_offset_x10) == ESP_OK) {
        ESP_LOGI(TAG, "Loaded cabin offset %d x10", s_cabin_offset_x10);
    }
    if (nvs_get_i16(h, NVS_KEY_OUT_OFF, &s_outside_offset_x10) == ESP_OK) {
        ESP_LOGI(TAG, "Loaded outside offset %d x10", s_outside_offset_x10);
    }

    nvs_close(h);
}

static uint16_t ntc_read_mv(void) {
    if (!s_adc_inited) return 0;
    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, ADC_CHANNEL_6, &raw) != ESP_OK) {
        return 0;
    }
    if (raw < 0) raw = 0;
    if (raw > 4095) raw = 4095;
    return (uint16_t)((float)raw * NTC_VCC_MV / NTC_ADC_MAX);
}

static int16_t ntc_beta_temp_x10(uint16_t raw_mv) {
    if (raw_mv == 0 || raw_mv >= (uint16_t)NTC_VCC_MV) {
        return (int16_t)-1280;
    }
    float v_gpio = (float)raw_mv;
    float r_ntc = NTC_R_SERIES_OHM * v_gpio / (NTC_VCC_MV - v_gpio);
    if (r_ntc <= 0.0f) return (int16_t)-1280;

    float inv_t = (1.0f / NTC_T0_KELVIN) + (1.0f / NTC_BETA) * logf(r_ntc / NTC_R25_OHM);
    if (inv_t <= 0.0f) return (int16_t)-1280;
    float t_k = 1.0f / inv_t;
    float t_c = t_k - 273.15f;

    int16_t result = (int16_t)(t_c * 10.0f);
    if (result < -400) result = -400;
    if (result > 1250) result = 1250;
    return result;
}

static bool ntc_calibrated_temp_x10(uint16_t raw_mv, int16_t* out) {
    if (s_ntc_point_count < 3) return false;

    ntc_point_t sorted[3];
    memcpy(sorted, s_ntc_points, sizeof(sorted));
    for (int i = 0; i < 2; i++) {
        for (int j = i + 1; j < 3; j++) {
            if (sorted[j].raw_mv < sorted[i].raw_mv) {
                ntc_point_t tmp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = tmp;
            }
        }
    }

    if (raw_mv <= sorted[0].raw_mv) {
        *out = sorted[0].real_c_x10;
        return true;
    }
    if (raw_mv >= sorted[2].raw_mv) {
        *out = sorted[2].real_c_x10;
        return true;
    }

    for (int i = 0; i < 2; i++) {
        if (raw_mv >= sorted[i].raw_mv && raw_mv <= sorted[i+1].raw_mv) {
            float span = (float)(sorted[i+1].raw_mv - sorted[i].raw_mv);
            if (span <= 0.0f) {
                *out = sorted[i].real_c_x10;
                return true;
            }
            float t = (float)(raw_mv - sorted[i].raw_mv) / span;
            float v = (float)sorted[i].real_c_x10
                    + t * (float)(sorted[i+1].real_c_x10 - sorted[i].real_c_x10);
            *out = (int16_t)v;
            return true;
        }
    }

    *out = sorted[1].real_c_x10;
    return true;
}

static void ntc_process(void) {
    uint16_t raw_mv = ntc_read_mv();

    if (raw_mv < NTC_MV_MIN_VALID || raw_mv > NTC_MV_MAX_VALID) {
        if (s_ntc_status != SENSOR_STATUS_ERROR && !s_ntc_absent_logged) {
            ESP_LOGW(TAG, "NTC out of range (raw=%u mV), status=ERROR", raw_mv);
            s_ntc_absent_logged = true;
        }
        s_ntc_status = SENSOR_STATUS_ERROR;
        if (telemetry_lock(10)) {
            telemetry_get()->valid_temp_glass = false;
            telemetry_unlock();
        }
        return;
    }

    int16_t temp_x10;
    if (!ntc_calibrated_temp_x10(raw_mv, &temp_x10)) {
        temp_x10 = ntc_beta_temp_x10(raw_mv);
    }

    int8_t temp_c = (int8_t)(temp_x10 / 10);
    if (temp_x10 < 0 && (temp_x10 % 10) != 0) temp_c -= 1;

    if (s_ntc_status != SENSOR_STATUS_PRESENT) {
        ESP_LOGI(TAG, "NTC present (raw=%u mV, temp=%d.%d C)",
                 raw_mv, temp_x10 / 10, abs(temp_x10 % 10));
        s_ntc_absent_logged = false;
    }
    s_ntc_status = SENSOR_STATUS_PRESENT;

    if (telemetry_lock(10)) {
        telemetry_t* t = telemetry_get();
        t->temp_glass_c = temp_c;
        t->valid_temp_glass = true;
        telemetry_unlock();
    }
}

typedef struct {
    rmt_symbol_word_t symbols[RMT_SYMBOLS];
    size_t num_symbols;
} h11_rmt_event_t;

static bool h11_rmt_rx_done_callback(rmt_channel_handle_t channel,
                                     const rmt_rx_done_event_data_t *edata,
                                     void *user_ctx) {
    QueueHandle_t queue = (QueueHandle_t)user_ctx;
    h11_rmt_event_t event;
    event.num_symbols = edata->num_symbols;
    if (event.num_symbols > RMT_SYMBOLS) {
        event.num_symbols = RMT_SYMBOLS;
    }
    memcpy(event.symbols, edata->received_symbols,
           event.num_symbols * sizeof(rmt_symbol_word_t));
    
    BaseType_t higher_prio_task_woken = pdFALSE;
    xQueueSendFromISR(queue, &event, &higher_prio_task_woken);
    return higher_prio_task_woken == pdTRUE;
}

static esp_err_t h11_rmt_init(gpio_num_t gpio, rmt_channel_handle_t *out_chan, QueueHandle_t *out_queue) {
    *out_queue = xQueueCreate(1, sizeof(h11_rmt_event_t));
    if (*out_queue == NULL) return ESP_ERR_NO_MEM;

    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RESOLUTION_HZ,
        .mem_block_symbols = RMT_SYMBOLS,
        .gpio_num = gpio,
        .flags.invert_in = false,
        .flags.with_dma = false,
    };
    esp_err_t err = rmt_new_rx_channel(&rx_cfg, out_chan);
    if (err != ESP_OK) return err;

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = h11_rmt_rx_done_callback,
    };
    err = rmt_rx_register_event_callbacks(*out_chan, &cbs, *out_queue);
    if (err != ESP_OK) return err;

    err = rmt_enable(*out_chan);
    if (err != ESP_OK) return err;

    return ESP_OK;
}

static bool h11_read(rmt_channel_handle_t rmt, QueueHandle_t queue, gpio_num_t gpio,
                     uint8_t data[4]) {
    if (rmt == NULL || queue == NULL) return false;

    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << gpio),
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&out_cfg) != ESP_OK) return false;

    gpio_set_level(gpio, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(gpio, 1);
    esp_rom_delay_us(30);

    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&in_cfg) != ESP_OK) return false;

    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = 100,
        .signal_range_max_ns = 1000 * 1000,
    };
    static rmt_symbol_word_t raw_symbols[RMT_SYMBOLS];
    esp_err_t err = rmt_receive(rmt, raw_symbols, sizeof(raw_symbols), &rx_cfg);
    if (err != ESP_OK) return false;

    h11_rmt_event_t event;
    if (xQueueReceive(queue, &event, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;
    }

    if (event.num_symbols < 41) {
        return false;
    }

    rmt_symbol_word_t *item = &event.symbols[1];
    uint8_t bytes[5] = {0};

    for (int i = 0; i < 40; i++) {
        uint16_t duration = item->level0 ? item->duration0 : item->duration1;
        int bit = (duration < H11_BIT_THRESHOLD_US) ? 0 : 1;
        bytes[i / 8] = (bytes[i / 8] << 1) | bit;
        item++;
    }

    uint8_t checksum = bytes[0] + bytes[1] + bytes[2] + bytes[3];
    if (checksum != bytes[4]) {
        return false;
    }

    data[0] = bytes[0];
    data[1] = bytes[2];
    return true;
}

static void h11_process(rmt_channel_handle_t rmt, QueueHandle_t queue, gpio_num_t gpio,
                        bool is_cabin) {
    uint8_t data[4] = {0};
    if (!h11_read(rmt, queue, gpio, data)) {
        if (is_cabin) {
            if (!s_cabin_absent_logged) {
                ESP_LOGW(TAG, "Cabin H11: read failed (timeout or checksum)");
                s_cabin_absent_logged = true;
            }
            s_cabin_status = SENSOR_STATUS_ABSENT;
        } else {
            if (!s_outside_absent_logged) {
                ESP_LOGW(TAG, "Outside H11: read failed (timeout or checksum)");
                s_outside_absent_logged = true;
            }
            s_outside_status = SENSOR_STATUS_ABSENT;
        }
        return;
    }

    int8_t temp_c = (int8_t)data[1];
    uint8_t hum = data[0];
    int16_t offset = is_cabin ? s_cabin_offset_x10 : s_outside_offset_x10;

    int temp_x10 = temp_c * 10 + offset;
    int8_t final_temp_c = (int8_t)(temp_x10 / 10);
    if (temp_x10 < 0 && (temp_x10 % 10) != 0) final_temp_c -= 1;

    if (telemetry_lock(10)) {
        telemetry_t* t = telemetry_get();
        if (is_cabin) {
            t->temp_cabin_c = final_temp_c;
            t->hum_cabin_pct = hum;
            t->valid_temp_cabin = true;
            t->valid_hum_cabin = true;
            s_cabin_status = SENSOR_STATUS_PRESENT;
            s_cabin_absent_logged = false;
        } else {
            t->temp_outside_c = final_temp_c;
            t->hum_outside_pct = hum;
            t->valid_temp_outside = true;
            t->valid_hum_outside = true;
            s_outside_status = SENSOR_STATUS_PRESENT;
            s_outside_absent_logged = false;
        }
        telemetry_unlock();
    }
}

static bool s_condensation_state = false;
static bool s_condensation_valid = false;

static void update_condensation(int8_t t_cabin, uint8_t rh_cabin, int8_t t_glass) {
    if (rh_cabin == 0) {
        s_condensation_valid = false;
        return;
    }
    float t = (float)t_cabin;
    float rh = (float)rh_cabin;
    float a = 17.27f;
    float b = 237.7f;
    float alpha = (a * t) / (b + t) + logf(rh / 100.0f);
    float t_dew = (b * alpha) / (a - alpha);

    if (!s_condensation_valid) {
        s_condensation_state = (t_glass < t_dew);
        s_condensation_valid = true;
    } else {
        if (t_glass < t_dew - 1.0f) {
            s_condensation_state = true;
        } else if (t_glass > t_dew + 1.0f) {
            s_condensation_state = false;
        }
    }
}

esp_err_t sensors_begin(void) {
    adc_oneshot_unit_init_cfg_t adc_init = {
        .unit_id = ADC_UNIT_1,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&adc_init, &s_adc_handle) == ESP_OK) {
        adc_oneshot_chan_cfg_t chan_cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        if (adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_6, &chan_cfg) == ESP_OK) {
            s_adc_inited = true;
            ESP_LOGI(TAG, "NTC ADC initialized (GPIO%d)", NTC_GPIO);
        }
    } else {
        ESP_LOGW(TAG, "NTC ADC init failed, NTC will be ABSENT");
    }

    if (h11_rmt_init(H11_CABIN_GPIO, &s_cabin_rmt, &s_cabin_queue) != ESP_OK) {
        ESP_LOGW(TAG, "Cabin H11 RMT init failed, will be ABSENT");
        s_cabin_rmt = NULL;
    } else {
        ESP_LOGI(TAG, "Cabin H11 RMT initialized (GPIO%d)", H11_CABIN_GPIO);
    }

    if (h11_rmt_init(H11_OUTSIDE_GPIO, &s_outside_rmt, &s_outside_queue) != ESP_OK) {
        ESP_LOGW(TAG, "Outside H11 RMT init failed, will be ABSENT");
        s_outside_rmt = NULL;
    } else {
        ESP_LOGI(TAG, "Outside H11 RMT initialized (GPIO%d)", H11_OUTSIDE_GPIO);
    }

    nvs_load_all();

    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "Sensors initialized (NTC points=%d, cabin offset=%d, outside offset=%d)",
             s_ntc_point_count, s_cabin_offset_x10, s_outside_offset_x10);
    return ESP_OK;
}

void sensors_process(void) {
    uint32_t now = now_ms();

    if (now - s_last_ntc_ms >= NTC_INTERVAL_MS) {
        s_last_ntc_ms = now;
        ntc_process();
    }

    if (now - s_last_cabin_ms >= CABIN_INTERVAL_MS) {
        s_last_cabin_ms = now;
        if (s_cabin_rmt != NULL) {
            h11_process(s_cabin_rmt, s_cabin_queue, H11_CABIN_GPIO, true);
        }
    }

    if (now - s_last_outside_ms >= OUTSIDE_INTERVAL_MS) {
        s_last_outside_ms = now;
        if (s_outside_rmt != NULL) {
            h11_process(s_outside_rmt, s_outside_queue, H11_OUTSIDE_GPIO, false);
        }
    }

    if (now - s_last_recheck_ms >= RECHECK_INTERVAL_MS) {
        s_last_recheck_ms = now;
        if (s_cabin_status == SENSOR_STATUS_ABSENT) s_last_cabin_ms = 0;
        if (s_outside_status == SENSOR_STATUS_ABSENT) s_last_outside_ms = 0;
    }

    if (s_ntc_status == SENSOR_STATUS_PRESENT && s_cabin_status == SENSOR_STATUS_PRESENT) {
        int8_t t_cabin = 0;
        uint8_t rh_cabin = 0;
        int8_t t_glass = 0;
        bool ok = false;
        if (telemetry_lock(10)) {
            telemetry_t* t = telemetry_get();
            if (t->valid_temp_cabin && t->valid_hum_cabin && t->valid_temp_glass) {
                t_cabin = t->temp_cabin_c;
                rh_cabin = t->hum_cabin_pct;
                t_glass = t->temp_glass_c;
                ok = true;
            }
            telemetry_unlock();
        }
        if (ok) {
            update_condensation(t_cabin, rh_cabin, t_glass);
            if (telemetry_lock(10)) {
                telemetry_t* t = telemetry_get();
                t->condensation = s_condensation_state;
                t->valid_condensation = s_condensation_valid;
                telemetry_unlock();
            }
        }
    }
}

sensor_status_t sensors_get_status_ntc(void)     { return s_ntc_status; }
sensor_status_t sensors_get_status_cabin(void)   { return s_cabin_status; }
sensor_status_t sensors_get_status_outside(void) { return s_outside_status; }

esp_err_t sensors_ntc_set_point(int index, int16_t real_c_x10) {
    if (index < 0 || index > 2) return ESP_ERR_INVALID_ARG;
    if (s_ntc_status != SENSOR_STATUS_PRESENT) return ESP_ERR_INVALID_STATE;

    uint16_t raw = ntc_read_mv();
    s_ntc_points[index].raw_mv = raw;
    s_ntc_points[index].real_c_x10 = real_c_x10;
    s_ntc_points[index].valid = true;

    int count = 0;
    for (int i = 0; i < 3; i++) if (s_ntc_points[i].valid) count++;
    s_ntc_point_count = count;

    nvs_save_ntc_points();
    ESP_LOGI(TAG, "NTC point %d set: raw=%u mV -> %d.%d C (total %d/3)",
             index, raw, real_c_x10 / 10, abs(real_c_x10 % 10), count);
    return ESP_OK;
}

esp_err_t sensors_ntc_reset_points(void) {
    memset(s_ntc_points, 0, sizeof(s_ntc_points));
    s_ntc_point_count = 0;
    nvs_save_ntc_points();
    ESP_LOGI(TAG, "NTC points reset");
    return ESP_OK;
}

int sensors_ntc_get_point_count(void) {
    return s_ntc_point_count;
}

esp_err_t sensors_h11_set_offset(bool is_cabin, int16_t offset_c_x10) {
    if (is_cabin) s_cabin_offset_x10 = offset_c_x10;
    else          s_outside_offset_x10 = offset_c_x10;
    nvs_save_h11_offset(is_cabin);
    ESP_LOGI(TAG, "%s H11 offset set: %d.%d C",
             is_cabin ? "Cabin" : "Outside",
             offset_c_x10 / 10, abs(offset_c_x10 % 10));
    return ESP_OK;
}

esp_err_t sensors_h11_reset_offset(bool is_cabin) {
    return sensors_h11_set_offset(is_cabin, 0);
}

int16_t sensors_h11_get_offset(bool is_cabin) {
    return is_cabin ? s_cabin_offset_x10 : s_outside_offset_x10;
}