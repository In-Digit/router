// /home/mrak/projects/ESP-IDF/esp-router2/components/wifi_ap/wifi_ap.c
#include "wifi_ap.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_mac.h"

#include "driver/gpio.h"
#include "lwip/inet.h"
#include "dhcpserver/dhcpserver.h"

static const char* TAG = "WIFI_AP";

// --- Конфигурация AP ---
#define WIFI_AP_SSID         "Fiona-net"
#define WIFI_AP_PASS         "Ford-Fiona"
#define WIFI_AP_CHANNEL      6
#define WIFI_AP_MAX_CONN     8

// DHCP-пул: .2 – .9 (ESP не дружит с >8 клиентами).
// .1 — сама ESP (шлюз).
// 0xC0A80402 = 192.168.4.2, 0xC0A80409 = 192.168.4.9.
#define DHCP_POOL_START      0xC0A80402UL
#define DHCP_POOL_END        0xC0A80409UL

// LED на GPIO2 (strapping-пин: до esp_wifi_start() держим LOW)
#define LED_GPIO             GPIO_NUM_2
#define LED_TOGGLE_PERIOD_US (1000 * 1000)   // 1 с → полный цикл 2 с

static esp_netif_t*       s_ap_netif  = NULL;
static esp_timer_handle_t s_led_timer = NULL;
static bool               s_led_level = false;

// ---------------------------------------------------------------------------
// LED
// ---------------------------------------------------------------------------

static void led_timer_cb(void* arg) {
    s_led_level = !s_led_level;
    gpio_set_level(LED_GPIO, s_led_level ? 1 : 0);
}

static esp_err_t led_init(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config failed");

    // Явный LOW: strapping-требование и "выключен до готовности сети"
    gpio_set_level(LED_GPIO, 0);

    const esp_timer_create_args_t args = {
        .callback = &led_timer_cb,
        .name     = "led_blink",
    };
    return esp_timer_create(&args, &s_led_timer);
}

// ---------------------------------------------------------------------------
// DHCP-пул
// ---------------------------------------------------------------------------

static esp_err_t setup_dhcp_pool(esp_netif_t* netif) {
    esp_netif_dhcps_stop(netif);

    dhcps_lease_t lease = {
        .enable        = true,
        .start_ip.addr = htonl(DHCP_POOL_START),
        .end_ip.addr   = htonl(DHCP_POOL_END),
    };

    esp_err_t err = esp_netif_dhcps_option(
        netif,
        ESP_NETIF_OP_SET,
        ESP_NETIF_REQUESTED_IP_ADDRESS,
        &lease,
        sizeof(lease));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_dhcps_option failed: %s", esp_err_to_name(err));
        esp_netif_dhcps_start(netif);
        return err;
    }

    err = esp_netif_dhcps_start(netif);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_dhcps_start failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "DHCP pool: 192.168.4.2 - 192.168.4.9");
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Wi-Fi event handler
// ---------------------------------------------------------------------------

static void wifi_event_handler(void* arg, esp_event_base_t base,
                               int32_t id, void* data) {
    if (base != WIFI_EVENT) return;

    switch (id) {
        case WIFI_EVENT_AP_START:
            ESP_LOGI(TAG, "AP started");
            break;

        case WIFI_EVENT_AP_STACONNECTED: {
            wifi_event_ap_staconnected_t* e = (wifi_event_ap_staconnected_t*)data;
            ESP_LOGI(TAG, "STA connected: " MACSTR, MAC2STR(e->mac));
            break;
        }

        case WIFI_EVENT_AP_STADISCONNECTED: {
            wifi_event_ap_stadisconnected_t* e = (wifi_event_ap_stadisconnected_t*)data;
            ESP_LOGI(TAG, "STA disconnected: " MACSTR, MAC2STR(e->mac));
            break;
        }

        default:
            break;
    }
}

// ---------------------------------------------------------------------------
// Инициализация Wi-Fi AP
// ---------------------------------------------------------------------------

static esp_err_t wifi_init_ap(void) {
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif_init failed");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop create failed");

    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (!s_ap_netif) {
        ESP_LOGE(TAG, "esp_netif_create_default_wifi_ap returned NULL");
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "esp_wifi_init failed");

    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                   &wifi_event_handler, NULL),
        TAG, "event handler register failed");

    wifi_config_t wifi_config = {
        .ap = {
            .ssid           = WIFI_AP_SSID,
            .ssid_len       = strlen(WIFI_AP_SSID),
            .channel        = WIFI_AP_CHANNEL,
            .password       = WIFI_AP_PASS,
            .max_connection = WIFI_AP_MAX_CONN,
            .authmode       = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg        = {
                .required = false,
            },
        },
    };

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "set_mode failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &wifi_config),
                        TAG, "set_config failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi_start failed");

    // Критично для UDP: без сна. Дополняет CONFIG_PM_ENABLE=n.
    esp_wifi_set_ps(WIFI_PS_NONE);

    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Публичный API
// ---------------------------------------------------------------------------

esp_err_t wifi_ap_init(void) {
    ESP_RETURN_ON_ERROR(led_init(), TAG, "led_init failed");
    ESP_RETURN_ON_ERROR(wifi_init_ap(), TAG, "wifi_init_ap failed");

    ESP_RETURN_ON_ERROR(
        esp_timer_start_periodic(s_led_timer, LED_TOGGLE_PERIOD_US),
        TAG, "esp_timer_start_periodic failed");

    ESP_RETURN_ON_ERROR(setup_dhcp_pool(s_ap_netif), TAG, "dhcp pool setup failed");

    ESP_LOGI(TAG, "SoftAP '%s' up, channel %d, gateway 192.168.4.1",
             WIFI_AP_SSID, WIFI_AP_CHANNEL);
    return ESP_OK;
}

esp_netif_t* wifi_ap_get_netif(void) {
    return s_ap_netif;
}