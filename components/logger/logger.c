// /home/mrak/projects/ESP-IDF/esp-router2/components/logger/logger.c
#include "logger.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_log.h"

static const char* TAG = "LOGGER";

// Пин-выключатель. INPUT_PULLUP:
//   разомкнут -> HIGH -> логи выключены
//   замкнут на GND -> LOW -> логи включены
#define LOGGER_ENABLE_GPIO  GPIO_NUM_27

// Флаг в RAM. Читается инлайн-функцией logger_is_enabled().
bool s_logger_enabled = false;

void logger_init(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LOGGER_ENABLE_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        // Пин не сконфигурирован — логи выключены. Это безопасный дефолт:
        // система работает, просто молча.
        s_logger_enabled = false;
        // ESP_LOGx напрямую: logger ещё не работает.
        ESP_LOGW(TAG, "gpio_config(GPIO%d) failed: %s, logs disabled",
                 LOGGER_ENABLE_GPIO, esp_err_to_name(err));
        return;
    }

    // Небольшая пауза на стабилизацию подтяжки (как с GPIO13 эмуляции).
    vTaskDelay(pdMS_TO_TICKS(10));

    int level = gpio_get_level(LOGGER_ENABLE_GPIO);
    s_logger_enabled = (level == 0);

    // Первое сообщение — напрямую через ESP_LOGx, чтобы оно было видно
    // даже если логи только что выключены (диагностика старта).
    if (s_logger_enabled) {
        ESP_LOGW(TAG, "========================================");
        ESP_LOGW(TAG, "LOGGER ENABLED (GPIO%d tied to GND)", LOGGER_ENABLE_GPIO);
        ESP_LOGW(TAG, "========================================");
    } else {
        ESP_LOGI(TAG, "Logger disabled (GPIO%d high / not connected)",
                 LOGGER_ENABLE_GPIO);
    }
}