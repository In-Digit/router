// /home/mrak/projects/ESP-IDF/esp-router2/components/web_server/web_server.c
#include "web_server.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_system.h"

#include "cJSON.h"

#include "telemetry.h"
#include "udp_core.h"
#include "device_registry.h"
#include "wifi_ap.h"
#include "calibration.h"
#include "sensors.h"
#include "pid_calibrator.h"

static const char* TAG = "WEB_SRV";

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t admin_html_start[] asm("_binary_admin_html_start");
extern const uint8_t admin_html_end[]   asm("_binary_admin_html_end");

#define MAX_WEB_CLIENTS 8

typedef struct {
    uint8_t mac[6];
    int64_t connect_time_us;
    bool    active;
} client_info_t;

static client_info_t s_clients[MAX_WEB_CLIENTS];
static SemaphoreHandle_t s_clients_mutex = NULL;

static void wifi_event_handler(void* arg, esp_event_base_t base,
                               int32_t id, void* data) {
    if (base != WIFI_EVENT) return;

    if (id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* e = (wifi_event_ap_staconnected_t*)data;
        if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            for (int i = 0; i < MAX_WEB_CLIENTS; i++) {
                if (!s_clients[i].active) {
                    memcpy(s_clients[i].mac, e->mac, 6);
                    s_clients[i].connect_time_us = esp_timer_get_time();
                    s_clients[i].active = true;
                    break;
                }
            }
            xSemaphoreGive(s_clients_mutex);
        }
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* e = (wifi_event_ap_stadisconnected_t*)data;
        if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            for (int i = 0; i < MAX_WEB_CLIENTS; i++) {
                if (s_clients[i].active &&
                    memcmp(s_clients[i].mac, e->mac, 6) == 0) {
                    s_clients[i].active = false;
                    break;
                }
            }
            xSemaphoreGive(s_clients_mutex);
        }
    }
}

static int64_t get_connect_time(const uint8_t* mac) {
    int64_t result = 0;
    if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        for (int i = 0; i < MAX_WEB_CLIENTS; i++) {
            if (s_clients[i].active &&
                memcmp(s_clients[i].mac, mac, 6) == 0) {
                result = s_clients[i].connect_time_us;
                break;
            }
        }
        xSemaphoreGive(s_clients_mutex);
    }
    return result;
}

// ---------------------------------------------------------------------------
// HTML
// ---------------------------------------------------------------------------

static esp_err_t root_get_handler(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, (const char*)index_html_start,
                    index_html_end - index_html_start);
    return ESP_OK;
}

static esp_err_t admin_get_handler(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, (const char*)admin_html_start,
                    admin_html_end - admin_html_start);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/telemetry
// ---------------------------------------------------------------------------

static esp_err_t api_telemetry_get_handler(httpd_req_t* req) {
    cJSON* root = cJSON_CreateObject();

    if (!telemetry_lock(100)) {
        cJSON_AddBoolToObject(root, "ok", false);
    } else {
        telemetry_t* t = telemetry_get();

        cJSON_AddBoolToObject(root, "ok", true);
        cJSON_AddBoolToObject(root, "emulation_mode", t->emulation_mode);
        cJSON_AddBoolToObject(root, "elm_connected", t->elm_connected);
        cJSON_AddBoolToObject(root, "obd_responsive", t->obd_responsive);

        if (t->valid_rpm)     cJSON_AddNumberToObject(root, "rpm",     t->rpm);
        else                  cJSON_AddNullToObject  (root, "rpm");
        if (t->valid_speed)   cJSON_AddNumberToObject(root, "speed",   t->speed_kmh);
        else                  cJSON_AddNullToObject  (root, "speed");
        if (t->valid_coolant) cJSON_AddNumberToObject(root, "coolant", t->coolant_c);
        else                  cJSON_AddNullToObject  (root, "coolant");
        if (t->valid_voltage) cJSON_AddNumberToObject(root, "voltage", t->voltage_v);
        else                  cJSON_AddNullToObject  (root, "voltage");
        if (t->valid_maf)     cJSON_AddNumberToObject(root, "maf",     t->maf_gs);
        else                  cJSON_AddNullToObject  (root, "maf");

        if (t->valid_gear) {
            cJSON_AddNumberToObject(root, "gear", t->gear);
            cJSON_AddNumberToObject(root, "gear_confidence", t->gear_confidence);
        } else {
            cJSON_AddNullToObject(root, "gear");
            cJSON_AddNullToObject(root, "gear_confidence");
        }

        if (t->valid_fuel_rate_lph)
            cJSON_AddNumberToObject(root, "fuel_rate_lph", t->fuel_rate_lph);
        else
            cJSON_AddNullToObject(root, "fuel_rate_lph");
        if (t->valid_fuel_l100_window)
            cJSON_AddNumberToObject(root, "fuel_l100_window", t->fuel_l100_window);
        else
            cJSON_AddNullToObject(root, "fuel_l100_window");
        if (t->valid_fuel_l100_avg)
            cJSON_AddNumberToObject(root, "fuel_l100_avg", t->fuel_l100_avg);
        else
            cJSON_AddNullToObject(root, "fuel_l100_avg");

        cJSON_AddNumberToObject(root, "fuel_consumed_ml", (double)t->fuel_consumed_ml);
        cJSON_AddNumberToObject(root, "distance_m",       (double)t->distance_m);

        if (t->valid_temp_cabin)
            cJSON_AddNumberToObject(root, "temp_cabin", t->temp_cabin_c);
        else
            cJSON_AddNullToObject(root, "temp_cabin");
        if (t->valid_hum_cabin)
            cJSON_AddNumberToObject(root, "hum_cabin", t->hum_cabin_pct);
        else
            cJSON_AddNullToObject(root, "hum_cabin");
        if (t->valid_temp_outside)
            cJSON_AddNumberToObject(root, "temp_outside", t->temp_outside_c);
        else
            cJSON_AddNullToObject(root, "temp_outside");
        if (t->valid_hum_outside)
            cJSON_AddNumberToObject(root, "hum_outside", t->hum_outside_pct);
        else
            cJSON_AddNullToObject(root, "hum_outside");
        if (t->valid_temp_glass)
            cJSON_AddNumberToObject(root, "temp_glass", t->temp_glass_c);
        else
            cJSON_AddNullToObject(root, "temp_glass");
        if (t->valid_condensation)
            cJSON_AddBoolToObject(root, "condensation", t->condensation);
        else
            cJSON_AddNullToObject(root, "condensation");

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        cJSON_AddNumberToObject(root, "last_elm_ago_ms",
                                t->last_elm_response_ms ? (now_ms - t->last_elm_response_ms) : -1);
        cJSON_AddNumberToObject(root, "last_obd_ago_ms",
                                t->last_obd_response_ms ? (now_ms - t->last_obd_response_ms) : -1);

        telemetry_unlock();
    }

    char* json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/devices
// ---------------------------------------------------------------------------

static esp_err_t api_devices_get_handler(httpd_req_t* req) {
    cJSON* root = cJSON_CreateObject();
    cJSON* devices = cJSON_CreateArray();

    typedef struct {
        uint8_t mac[6];
        char    ip[16];
        int64_t connected_sec;
    } online_t;

    online_t online[MAX_WEB_CLIENTS];
    int online_count = 0;

    esp_netif_t* ap_netif = wifi_ap_get_netif();
    if (ap_netif != NULL) {
        wifi_sta_list_t sta_list;
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
            for (int i = 0; i < sta_list.num && online_count < MAX_WEB_CLIENTS; i++) {
                esp_netif_pair_mac_ip_t client = {0};
                memcpy(client.mac, sta_list.sta[i].mac, 6);

                esp_err_t ret = esp_netif_dhcps_get_clients_by_mac(ap_netif, 1, &client);
                if (ret != ESP_OK || client.ip.addr == 0) continue;

                memcpy(online[online_count].mac, client.mac, 6);
                snprintf(online[online_count].ip, sizeof(online[online_count].ip),
                         IPSTR, IP2STR(&client.ip));

                int64_t ct = get_connect_time(client.mac);
                online[online_count].connected_sec = ct > 0
                    ? (esp_timer_get_time() - ct) / 1000000LL : 0;
                online_count++;
            }
        }
    }

    device_entry_t entries[DEVICE_REGISTRY_MAX_DEVICES];
    int entry_count = device_registry_get_all(entries, DEVICE_REGISTRY_MAX_DEVICES);
    if (entry_count < 0) entry_count = 0;

    bool online_used[MAX_WEB_CLIENTS] = {false};

    for (int i = 0; i < entry_count; i++) {
        cJSON* dev = cJSON_CreateObject();
        char mac_str[18];
        snprintf(mac_str, sizeof(mac_str),
                 "%02X:%02X:%02X:%02X:%02X:%02X",
                 entries[i].mac[0], entries[i].mac[1], entries[i].mac[2],
                 entries[i].mac[3], entries[i].mac[4], entries[i].mac[5]);

        cJSON_AddStringToObject(dev, "mac", mac_str);
        cJSON_AddStringToObject(dev, "alias", entries[i].alias);

        bool found = false;
        for (int j = 0; j < online_count; j++) {
            if (memcmp(entries[i].mac, online[j].mac, 6) == 0) {
                cJSON_AddBoolToObject(dev, "online", true);
                cJSON_AddStringToObject(dev, "ip", online[j].ip);
                cJSON_AddNumberToObject(dev, "connected_sec", (double)online[j].connected_sec);
                online_used[j] = true;
                found = true;
                break;
            }
        }
        if (!found) {
            cJSON_AddBoolToObject(dev, "online", false);
            cJSON_AddStringToObject(dev, "ip", "");
            cJSON_AddNumberToObject(dev, "connected_sec", 0);
        }
        cJSON_AddItemToArray(devices, dev);
    }

    for (int j = 0; j < online_count; j++) {
        if (online_used[j]) continue;
        cJSON* dev = cJSON_CreateObject();
        char mac_str[18];
        snprintf(mac_str, sizeof(mac_str),
                 "%02X:%02X:%02X:%02X:%02X:%02X",
                 online[j].mac[0], online[j].mac[1], online[j].mac[2],
                 online[j].mac[3], online[j].mac[4], online[j].mac[5]);
        cJSON_AddStringToObject(dev, "mac", mac_str);
        cJSON_AddStringToObject(dev, "alias", "Unknown");
        cJSON_AddBoolToObject(dev, "online", true);
        cJSON_AddStringToObject(dev, "ip", online[j].ip);
        cJSON_AddNumberToObject(dev, "connected_sec", (double)online[j].connected_sec);
        cJSON_AddItemToArray(devices, dev);
    }

    cJSON_AddItemToObject(root, "devices", devices);
    cJSON_AddNumberToObject(root, "udp_tx", udp_core_get_tx_count());
    cJSON_AddNumberToObject(root, "udp_rx", udp_core_get_rx_count());

    char* json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/alias POST
// ---------------------------------------------------------------------------

static esp_err_t api_alias_post_handler(httpd_req_t* req) {
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON* root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* mac_json   = cJSON_GetObjectItem(root, "mac");
    cJSON* alias_json = cJSON_GetObjectItem(root, "alias");

    if (!cJSON_IsString(mac_json) || !cJSON_IsString(alias_json)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing mac or alias");
        return ESP_FAIL;
    }

    if (strlen(mac_json->valuestring) != 17) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            "MAC must be XX:XX:XX:XX:XX:XX");
        return ESP_FAIL;
    }

    unsigned int m0, m1, m2, m3, m4, m5;
    int parsed = sscanf(mac_json->valuestring, "%02x:%02x:%02x:%02x:%02x:%02x",
                        &m0, &m1, &m2, &m3, &m4, &m5);
    if (parsed != 6) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid MAC format");
        return ESP_FAIL;
    }
    uint8_t mac[6] = {
        (uint8_t)m0, (uint8_t)m1, (uint8_t)m2,
        (uint8_t)m3, (uint8_t)m4, (uint8_t)m5
    };

    esp_err_t err = device_registry_set_alias(mac, alias_json->valuestring);
    cJSON_Delete(root);

    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else if (err == ESP_ERR_NO_MEM) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Registry full");
        return ESP_FAIL;
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/device/remove POST
// ---------------------------------------------------------------------------

static esp_err_t api_device_remove_post_handler(httpd_req_t* req) {
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON* root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* mac_json = cJSON_GetObjectItem(root, "mac");
    if (!cJSON_IsString(mac_json) || strlen(mac_json->valuestring) != 17) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing or invalid mac");
        return ESP_FAIL;
    }

    unsigned int m0, m1, m2, m3, m4, m5;
    int parsed = sscanf(mac_json->valuestring, "%02x:%02x:%02x:%02x:%02x:%02x",
                        &m0, &m1, &m2, &m3, &m4, &m5);
    cJSON_Delete(root);

    if (parsed != 6) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid MAC format");
        return ESP_FAIL;
    }
    uint8_t mac[6] = {
        (uint8_t)m0, (uint8_t)m1, (uint8_t)m2,
        (uint8_t)m3, (uint8_t)m4, (uint8_t)m5
    };

    esp_err_t err = device_registry_remove(mac);
    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else if (err == ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found in registry");
        return ESP_FAIL;
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Remove failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/calibration GET
// ---------------------------------------------------------------------------

static esp_err_t api_calibration_get_handler(httpd_req_t* req) {
    cJSON* root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON_AddNumberToObject(root, "k_fuel",  calibration_get_fuel());
    cJSON_AddNumberToObject(root, "k_odo",   calibration_get_odo());
    cJSON_AddNumberToObject(root, "k_tire",  calibration_get_tire());
    cJSON_AddNumberToObject(root, "k_distance", calibration_get_distance());

    cJSON_AddNumberToObject(root, "ntc_points", sensors_ntc_get_point_count());
    cJSON_AddNumberToObject(root, "h11_cabin_off", sensors_h11_get_offset(true) / 10.0);
    cJSON_AddNumberToObject(root, "h11_outside_off", sensors_h11_get_offset(false) / 10.0);

    char* json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/calibration/snapshot POST  { "type": "odo"|"fuel"|"tire" }
// ---------------------------------------------------------------------------

static esp_err_t api_calibration_snapshot_post_handler(httpd_req_t* req) {
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON* root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* type_json = cJSON_GetObjectItem(root, "type");
    if (!cJSON_IsString(type_json)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing type");
        return ESP_FAIL;
    }

    esp_err_t err = ESP_ERR_INVALID_ARG;
    const char* t = type_json->valuestring;
    if (strcmp(t, "odo") == 0) {
        err = calibration_snapshot_odo();
    } else if (strcmp(t, "fuel") == 0) {
        err = calibration_snapshot_fuel();
    } else if (strcmp(t, "tire") == 0) {
        err = calibration_snapshot_tire();
    }
    cJSON_Delete(root);

    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else if (err == ESP_ERR_TIMEOUT) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Telemetry lock timeout");
        return ESP_FAIL;
    } else {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown type");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/calibration/apply POST
// ---------------------------------------------------------------------------

static esp_err_t api_calibration_apply_post_handler(httpd_req_t* req) {
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON* root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* type_json  = cJSON_GetObjectItem(root, "type");
    cJSON* value_json = cJSON_GetObjectItem(root, "value");
    if (!cJSON_IsString(type_json) || !cJSON_IsNumber(value_json)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing type or value");
        return ESP_FAIL;
    }

    float value = (float)value_json->valuedouble;
    esp_err_t err = ESP_ERR_INVALID_ARG;
    const char* t = type_json->valuestring;
    if (strcmp(t, "odo") == 0) {
        err = calibration_apply_odo(value);
    } else if (strcmp(t, "fuel") == 0) {
        err = calibration_apply_fuel(value);
    } else if (strcmp(t, "tire") == 0) {
        err = calibration_apply_tire(value);
    }
    cJSON_Delete(root);

    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else if (err == ESP_ERR_INVALID_STATE) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "No base snapshot or zero delta");
    } else if (err == ESP_ERR_INVALID_ARG) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid type or value");
        return ESP_FAIL;
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Apply failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/calibration/reset POST
// ---------------------------------------------------------------------------

static esp_err_t api_calibration_reset_post_handler(httpd_req_t* req) {
    esp_err_t err = calibration_reset();
    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Reset failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/sensors/calibration POST
// ---------------------------------------------------------------------------

static esp_err_t api_sensors_calibration_post_handler(httpd_req_t* req) {
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON* root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON* type_json  = cJSON_GetObjectItem(root, "type");
    cJSON* value_json = cJSON_GetObjectItem(root, "value");
    cJSON* index_json = cJSON_GetObjectItem(root, "index");

    if (!cJSON_IsString(type_json) || !cJSON_IsNumber(value_json)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing type or value");
        return ESP_FAIL;
    }

    float value = (float)value_json->valuedouble;
    int16_t val_x10 = (int16_t)(value * 10.0f);
    const char* t = type_json->valuestring;

    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (strcmp(t, "ntc") == 0) {
        if (!cJSON_IsNumber(index_json)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing index for NTC");
            return ESP_FAIL;
        }
        int index = (int)index_json->valuedouble;
        err = sensors_ntc_set_point(index, val_x10);
    } else if (strcmp(t, "h11_cabin") == 0) {
        err = sensors_h11_set_offset(true, val_x10);
    } else if (strcmp(t, "h11_outside") == 0) {
        err = sensors_h11_set_offset(false, val_x10);
    }
    cJSON_Delete(root);

    if (err == ESP_OK) {
        httpd_resp_sendstr(req, "OK");
    } else if (err == ESP_ERR_INVALID_STATE) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "Sensor not present");
    } else {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid type/index/value");
        return ESP_FAIL;
    }
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// /api/pid/recalibrate POST
// ---------------------------------------------------------------------------

static esp_err_t api_pid_recalibrate_post_handler(httpd_req_t* req) {
    ESP_LOGW(TAG, "PID recalibration requested, erasing timings and rebooting");
    httpd_resp_sendstr(req, "OK, rebooting");

    esp_err_t err = pid_calibrator_reset();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pid_calibrator_reset failed: %s", esp_err_to_name(err));
    }

    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Инициализация
// ---------------------------------------------------------------------------

esp_err_t web_server_init(void) {
    if (s_clients_mutex == NULL) {
        s_clients_mutex = xSemaphoreCreateMutex();
        if (s_clients_mutex == NULL) {
            ESP_LOGE(TAG, "mutex create failed");
            return ESP_FAIL;
        }
    }

    esp_err_t err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "wifi_event_handler_register failed: %s", esp_err_to_name(err));
    }

    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 16;

    // КРИТИЧЕСКИЙ ФИКС: при исчерпании сокетов закрываем самый старый,
    // чтобы принять новый. Лечит "httpd_accept_conn: error in accept (23)".
    // При слабом Wi-Fi соединения "зависают" и не закрываются вовремя,
    // из-за чего новые accept() падают с ENFILE.
    config.lru_purge_enable = true;

    err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        return err;
    }

    httpd_uri_t uri_root             = { .uri = "/",                         .method = HTTP_GET,  .handler = root_get_handler };
    httpd_uri_t uri_admin            = { .uri = "/admin.html",               .method = HTTP_GET,  .handler = admin_get_handler };
    httpd_uri_t uri_telemetry        = { .uri = "/api/telemetry",            .method = HTTP_GET,  .handler = api_telemetry_get_handler };
    httpd_uri_t uri_devices          = { .uri = "/api/devices",              .method = HTTP_GET,  .handler = api_devices_get_handler };
    httpd_uri_t uri_alias_post       = { .uri = "/api/alias",                .method = HTTP_POST, .handler = api_alias_post_handler };
    httpd_uri_t uri_dev_remove       = { .uri = "/api/device/remove",        .method = HTTP_POST, .handler = api_device_remove_post_handler };
    httpd_uri_t uri_calib_get        = { .uri = "/api/calibration",          .method = HTTP_GET,  .handler = api_calibration_get_handler };
    httpd_uri_t uri_calib_snapshot   = { .uri = "/api/calibration/snapshot", .method = HTTP_POST, .handler = api_calibration_snapshot_post_handler };
    httpd_uri_t uri_calib_apply      = { .uri = "/api/calibration/apply",    .method = HTTP_POST, .handler = api_calibration_apply_post_handler };
    httpd_uri_t uri_calib_reset      = { .uri = "/api/calibration/reset",    .method = HTTP_POST, .handler = api_calibration_reset_post_handler };
    httpd_uri_t uri_sensors_calib    = { .uri = "/api/sensors/calibration",  .method = HTTP_POST, .handler = api_sensors_calibration_post_handler };
    httpd_uri_t uri_pid_recalib      = { .uri = "/api/pid/recalibrate",      .method = HTTP_POST, .handler = api_pid_recalibrate_post_handler };

    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_admin);
    httpd_register_uri_handler(server, &uri_telemetry);
    httpd_register_uri_handler(server, &uri_devices);
    httpd_register_uri_handler(server, &uri_alias_post);
    httpd_register_uri_handler(server, &uri_dev_remove);
    httpd_register_uri_handler(server, &uri_calib_get);
    httpd_register_uri_handler(server, &uri_calib_snapshot);
    httpd_register_uri_handler(server, &uri_calib_apply);
    httpd_register_uri_handler(server, &uri_calib_reset);
    httpd_register_uri_handler(server, &uri_sensors_calib);
    httpd_register_uri_handler(server, &uri_pid_recalib);

    ESP_LOGI(TAG, "Web server started. Open http://192.168.4.1");
    return ESP_OK;
}