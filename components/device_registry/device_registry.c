// /home/mrak/projects/ESP-IDF/esp-router2/components/device_registry/device_registry.c
#include "device_registry.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char* TAG = "DEV_REGISTRY";

// NVS namespace и ключ
#define NVS_NAMESPACE  "devices"
#define NVS_KEY_LIST   "list"

// Кэш в RAM
static device_entry_t    s_entries[DEVICE_REGISTRY_MAX_DEVICES];
static int               s_count = 0;
static SemaphoreHandle_t s_mutex = NULL;

// Максимальный размер blob'а:
// 1 (count) + 8 * (6 (mac) + 1 (alias_len) + 31 (alias без '\0')) = 305
#define BLOB_MAX_SIZE (1 + DEVICE_REGISTRY_MAX_DEVICES * \
                          (DEVICE_REGISTRY_MAC_LEN + 1 + DEVICE_REGISTRY_MAX_ALIAS - 1))

// ---------------------------------------------------------------------------
// Вспомогательные
// ---------------------------------------------------------------------------

// Найти индекс записи по MAC. -1, если нет.
static int find_entry(const uint8_t* mac) {
    for (int i = 0; i < s_count; i++) {
        if (memcmp(s_entries[i].mac, mac, DEVICE_REGISTRY_MAC_LEN) == 0) {
            return i;
        }
    }
    return -1;
}

// ---------------------------------------------------------------------------
// NVS
// ---------------------------------------------------------------------------

static esp_err_t load_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "NVS namespace not found, empty list");
        s_count = 0;
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t blob[BLOB_MAX_SIZE];
    size_t blob_len = sizeof(blob);
    err = nvs_get_blob(handle, NVS_KEY_LIST, blob, &blob_len);
    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No saved list, starting empty");
        s_count = 0;
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_get_blob failed: %s", esp_err_to_name(err));
        s_count = 0;
        return err;
    }

    if (blob_len < 1) {
        s_count = 0;
        return ESP_OK;
    }

    // Парсим blob
    uint8_t count = blob[0];
    if (count > DEVICE_REGISTRY_MAX_DEVICES) {
        count = DEVICE_REGISTRY_MAX_DEVICES;
    }

    size_t pos = 1;
    int parsed = 0;
    for (int i = 0; i < count; i++) {
        // mac
        if (pos + DEVICE_REGISTRY_MAC_LEN + 1 > blob_len) break;
        memcpy(s_entries[parsed].mac, &blob[pos], DEVICE_REGISTRY_MAC_LEN);
        pos += DEVICE_REGISTRY_MAC_LEN;

        // alias_len
        uint8_t alias_len = blob[pos++];
        if (alias_len >= DEVICE_REGISTRY_MAX_ALIAS) {
            alias_len = DEVICE_REGISTRY_MAX_ALIAS - 1;
        }

        // alias
        if (pos + alias_len > blob_len) break;
        memcpy(s_entries[parsed].alias, &blob[pos], alias_len);
        s_entries[parsed].alias[alias_len] = '\0';
        pos += alias_len;

        parsed++;
    }

    s_count = parsed;
    ESP_LOGI(TAG, "Loaded %d devices from NVS", s_count);
    return ESP_OK;
}

static esp_err_t save_to_nvs(void) {
    uint8_t blob[BLOB_MAX_SIZE];
    size_t pos = 0;

    // count
    blob[pos++] = (uint8_t)s_count;

    // Записи
    for (int i = 0; i < s_count; i++) {
        memcpy(&blob[pos], s_entries[i].mac, DEVICE_REGISTRY_MAC_LEN);
        pos += DEVICE_REGISTRY_MAC_LEN;

        size_t alias_len = strlen(s_entries[i].alias);
        if (alias_len >= DEVICE_REGISTRY_MAX_ALIAS) {
            alias_len = DEVICE_REGISTRY_MAX_ALIAS - 1;
        }
        blob[pos++] = (uint8_t)alias_len;

        memcpy(&blob[pos], s_entries[i].alias, alias_len);
        pos += alias_len;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open for save failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, NVS_KEY_LIST, blob, pos);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "save to NVS failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Saved %d devices to NVS (%u bytes)", s_count, (unsigned)pos);
    }
    return err;
}

// ---------------------------------------------------------------------------
// Публичный API
// ---------------------------------------------------------------------------

esp_err_t device_registry_begin(void) {
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL) {
            ESP_LOGE(TAG, "mutex create failed");
            return ESP_FAIL;
        }
    }
    return load_from_nvs();
}

esp_err_t device_registry_get_alias(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN],
                                    char* out_alias,
                                    size_t max_len) {
    if (out_alias == NULL || max_len == 0) return ESP_ERR_INVALID_ARG;
    if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    int idx = find_entry(mac);
    if (idx < 0) {
        xSemaphoreGive(s_mutex);
        out_alias[0] = '\0';
        return ESP_ERR_NOT_FOUND;
    }

    strlcpy(out_alias, s_entries[idx].alias, max_len);
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t device_registry_set_alias(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN],
                                    const char* alias) {
    if (alias == NULL) return ESP_ERR_INVALID_ARG;
    if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    int idx = find_entry(mac);
    if (idx < 0) {
        // Новая запись
        if (s_count >= DEVICE_REGISTRY_MAX_DEVICES) {
            xSemaphoreGive(s_mutex);
            return ESP_ERR_NO_MEM;
        }
        idx = s_count++;
        memcpy(s_entries[idx].mac, mac, DEVICE_REGISTRY_MAC_LEN);
    }

    strlcpy(s_entries[idx].alias, alias, DEVICE_REGISTRY_MAX_ALIAS);
    esp_err_t err = save_to_nvs();
    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "set_alias: " MACSTR " -> '%s' (%s)",
             MAC2STR(mac), alias, esp_err_to_name(err));
    return err;
}

esp_err_t device_registry_remove(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN]) {
    if (s_mutex == NULL) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    int idx = find_entry(mac);
    if (idx < 0) {
        xSemaphoreGive(s_mutex);
        return ESP_ERR_NOT_FOUND;
    }

    // Сдвиг оставшихся записей
    for (int i = idx; i < s_count - 1; i++) {
        s_entries[i] = s_entries[i + 1];
    }
    s_count--;

    esp_err_t err = save_to_nvs();
    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG, "remove: " MACSTR " (%s)", MAC2STR(mac), esp_err_to_name(err));
    return err;
}

int device_registry_get_all(device_entry_t* out_array, int max_count) {
    if (out_array == NULL || max_count <= 0) return -1;
    if (s_mutex == NULL) return -1;

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return -1;
    }

    int copy = (s_count < max_count) ? s_count : max_count;
    memcpy(out_array, s_entries, (size_t)copy * sizeof(device_entry_t));

    xSemaphoreGive(s_mutex);
    return copy;
}