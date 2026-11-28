// /home/mrak/projects/ESP-IDF/esp-router2/main/main.cpp
#include <cstdio>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include "driver/gpio.h"
#define EMU_DETECT_GPIO  GPIO_NUM_13

#include "logger.h"
#include "telemetry.h"
#include "obd_engine.h"
#include "data_engine.h"
#include "pid_calibrator.h"
#include "gear_detector.h"
#include "fuel_counter.h"
#include "calibration.h"
#include "sensors.h"
#include "device_registry.h"
#include "udp_core.h"
#include "wifi_ap.h"
#include "web_server.h"

static const char* TAG = "MAIN";

static const uint32_t PAUSE_AFTER_BT_MS       = 2000;
static const uint32_t PAUSE_AFTER_WIFI_MS     = 2000;
static const uint32_t PAUSE_AFTER_NETWORK_MS  = 1000;
static const uint32_t PAUSE_AFTER_SPP_MS      = 1000;
static const uint32_t PAUSE_AFTER_ATRV_MS     = 500;
static const uint32_t ECU_PROBE_TIMEOUT_MS    = 5000;

static OBDEngine s_obd;

// ---------------------------------------------------------------------------
// Задачи
// ---------------------------------------------------------------------------

static void data_task(void* pvParameters) {
    ESP_LOGI(TAG, "data_task started on core %d", xPortGetCoreID());
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(50);

    while (1) {
        if (telemetry_lock(10)) {
            telemetry_t* t = telemetry_get();
            t->elm_connected = s_obd.isConnected();
            telemetry_unlock();
        }

        if (s_obd.isEmulationMode()) {
            s_obd.updateEmulation();
        }

        data_engine_process();
        gear_detector_process();
        fuel_counter_process();
        sensors_process();

        vTaskDelayUntil(&last_wake, period);
    }
}

static void obd_reconnect_task(void* pvParameters) {
    ESP_LOGI(TAG, "obd_reconnect_task started on core %d", xPortGetCoreID());
    while (1) {
        s_obd.tryReconnectOnce();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void udp_tx_task(void* pvParameters) {
    ESP_LOGI(TAG, "udp_tx_task started on core %d", xPortGetCoreID());
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(250);
    while (1) {
        udp_core_send_stream();
        vTaskDelayUntil(&last_wake, period);
    }
}

static void udp_rx_task(void* pvParameters) {
    ESP_LOGI(TAG, "udp_rx_task started on core %d", xPortGetCoreID());
    while (1) {
        udp_core_process_rx();
    }
}

static void monitor_task(void* pvParameters) {
    ESP_LOGI(TAG, "monitor_task started on core %d", xPortGetCoreID());
    esp_task_wdt_add(NULL);
    int64_t last_heap_log_us = 0;
    while (1) {
        esp_task_wdt_reset();
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_heap_log_us >= 60LL * 1000000LL) {
            last_heap_log_us = now_us;
            ESP_LOGI(TAG, "Free heap (internal): %u bytes, UDP TX=%lu RX=%lu",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned long)udp_core_get_tx_count(),
                     (unsigned long)udp_core_get_rx_count());
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ---------------------------------------------------------------------------
// Проверка ЭБУ на старте
// ---------------------------------------------------------------------------
static void probe_ecu_at_startup(void) {
    ESP_LOGI(TAG, "Probing ECU (PID 0105, timeout %lu ms)...",
             (unsigned long)ECU_PROBE_TIMEOUT_MS);

    std::string response = s_obd.sendCommand("0105", ECU_PROBE_TIMEOUT_MS);

    bool ecu_alive = false;
    if (!response.empty() &&
        response.find("NO DATA") == std::string::npos &&
        response.find("UNABLE") == std::string::npos &&
        response.find("ERROR") == std::string::npos) {
        ecu_alive = true;
    }

    if (ecu_alive) {
        ESP_LOGI(TAG, "ECU responds (0105 raw: %s)", response.c_str());
    } else {
        ESP_LOGW(TAG, "ECU does not respond at startup (raw: '%s')",
                 response.c_str());
        ESP_LOGW(TAG, "This is normal if key is not turned / engine is off.");
    }
}

// ---------------------------------------------------------------------------
// app_main
// ---------------------------------------------------------------------------

extern "C" void app_main(void) {
    // Логгер — самым первым, чтобы всё дальнейшее логировалось (или нет)
    // в зависимости от джампера на GPIO27.
    logger_init();

    LOG_I(TAG, "=== Fiona-Net ESP-Router 2.0 boot ===");

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << EMU_DETECT_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    vTaskDelay(pdMS_TO_TICKS(20));
    bool emulation = (gpio_get_level(EMU_DETECT_GPIO) == 0);
    if (emulation) {
        LOG_W(TAG, "========== EMULATION MODE (GPIO13 tied to GND) ==========");
    } else {
        LOG_I(TAG, "REAL MODE (GPIO13 high)");
    }
    s_obd.setEmulationMode(emulation);

    // 1. NVS
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        LOG_W(TAG, "NVS needs erase");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // 2. Телеметрия
    telemetry_init();
    if (telemetry_lock(100)) {
        telemetry_get()->emulation_mode = emulation;
        telemetry_unlock();
    }

    // 2b. Калибровочные коэффициенты (до fuel_counter)
    ESP_ERROR_CHECK(calibration_begin());

    // 2c. Датчики (ADC, RMT, NVS)
    ESP_ERROR_CHECK(sensors_begin());

    // 2a. Реестр устройств
    ESP_ERROR_CHECK(device_registry_begin());

    // 3. Монотонные счётчики
    ESP_ERROR_CHECK(fuel_counter_begin());

    // -----------------------------------------------------------------------
    // Лестница старта радио: brownout off на весь блок.
    // -----------------------------------------------------------------------
    LOG_W(TAG, "Disabling brownout detector for radio init block...");
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    vTaskDelay(pdMS_TO_TICKS(100));

    LOG_I(TAG, "[1/5] BT module init");
    ESP_ERROR_CHECK(s_obd.begin());
    LOG_I(TAG, "Pause after BT: %lu ms", (unsigned long)PAUSE_AFTER_BT_MS);
    vTaskDelay(pdMS_TO_TICKS(PAUSE_AFTER_BT_MS));

    LOG_I(TAG, "[2-3/5] WiFi module + network (AP + DHCP)");
    ESP_ERROR_CHECK(wifi_ap_init());
    LOG_I(TAG, "Pause after WiFi+network: %lu ms",
             (unsigned long)(PAUSE_AFTER_WIFI_MS + PAUSE_AFTER_NETWORK_MS));
    vTaskDelay(pdMS_TO_TICKS(PAUSE_AFTER_WIFI_MS + PAUSE_AFTER_NETWORK_MS));

    LOG_I(TAG, "[4-5/5] SPP connect + ELM config + ATRV");
    if (emulation) {
        s_obd.connectWithConfig("", "");
    } else {
        if (!s_obd.connectWithConfig("00:1D:A5:07:05:17", "1234")) {
            LOG_W(TAG, "Initial ELM connect failed, reconnect task will retry");
        }
    }
    LOG_I(TAG, "Pause after SPP+ATRV: %lu ms", (unsigned long)PAUSE_AFTER_SPP_MS);
    vTaskDelay(pdMS_TO_TICKS(PAUSE_AFTER_SPP_MS));

    LOG_I(TAG, "Radio init block complete, re-enabling brownout detector.");
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 1);
    vTaskDelay(pdMS_TO_TICKS(PAUSE_AFTER_ATRV_MS));

    if (!emulation) {
        probe_ecu_at_startup();
    } else {
        LOG_I(TAG, "Emulation: ECU probe skipped (virtual ECU is alive)");
    }

    // Калибратор таймингов
    ESP_ERROR_CHECK(pid_calibrator_begin(&s_obd));

    // 4. UDP
    ESP_ERROR_CHECK(udp_core_begin());

    // 5. Очередь PID'ов
    ESP_ERROR_CHECK(data_engine_begin(&s_obd));

    // 6. Детектор передачи
    ESP_ERROR_CHECK(gear_detector_begin());

    // 7. HTTP-сервер
    ESP_ERROR_CHECK(web_server_init());

    // 8. Task Watchdog
    esp_task_wdt_config_t twdt_config = {
        .timeout_ms = 10000,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    ESP_ERROR_CHECK(esp_task_wdt_init(&twdt_config));

    // 9. Задачи
    BaseType_t rc;

    rc = xTaskCreatePinnedToCore(data_task, "data_task", 8192, NULL, 5, NULL, 0);
    if (rc != pdPASS) { LOG_E(TAG, "data_task create failed"); }

    rc = xTaskCreatePinnedToCore(obd_reconnect_task, "obd_reconnect_task",
                                  4096, NULL, 1, NULL, 1);
    if (rc != pdPASS) { LOG_E(TAG, "obd_reconnect_task create failed"); }

    rc = xTaskCreatePinnedToCore(udp_tx_task, "udp_tx_task", 4096, NULL, 4, NULL, 1);
    if (rc != pdPASS) { LOG_E(TAG, "udp_tx_task create failed"); }

    rc = xTaskCreatePinnedToCore(udp_rx_task, "udp_rx_task", 4096, NULL, 3, NULL, 1);
    if (rc != pdPASS) { LOG_E(TAG, "udp_rx_task create failed"); }

    rc = xTaskCreatePinnedToCore(monitor_task, "monitor_task", 3072, NULL, 2, NULL, 1);
    if (rc != pdPASS) { LOG_E(TAG, "monitor_task create failed"); }

    LOG_I(TAG, "=== Fiona-Net ESP-Router 2.0 ready ===");
}