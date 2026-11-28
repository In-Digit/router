// /home/mrak/projects/ESP-IDF/esp-router2/components/device_registry/include/device_registry.h
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Белый список "своих" устройств: MAC <-> алиас.
 *
 * Хранится в NVS одним blob'ом (namespace "devices", ключ "list").
 * Максимум 8 устройств (ESP не дружит с >8 клиентами Wi-Fi).
 *
 * Гости (телефоны, магнитолы) в список не попадают — они просто слушатели.
 * Список используется:
 *   - web_server (админка): отобразить, добавить, изменить алиас;
 *   - udp_core (будущий пакет 0xCC): разослать карту устройств клиентам.
 */

#define DEVICE_REGISTRY_MAX_DEVICES   8
#define DEVICE_REGISTRY_MAX_ALIAS     32    // включая '\0'
#define DEVICE_REGISTRY_MAC_LEN       6

typedef struct {
    uint8_t mac[DEVICE_REGISTRY_MAC_LEN];
    char    alias[DEVICE_REGISTRY_MAX_ALIAS];
} device_entry_t;

/**
 * Инициализация. Загружает список из NVS (если есть).
 * Требует, чтобы nvs_flash_init() уже был выполнен в main.
 * @return ESP_OK при успехе (даже если NVS пустая — начнём с пустого списка).
 */
esp_err_t device_registry_begin(void);

/**
 * Получить алиас по MAC.
 * @param mac MAC-адрес (6 байт).
 * @param[out] out_alias Буфер для алиаса.
 * @param max_len Размер буфера.
 * @return ESP_OK, ESP_ERR_NOT_FOUND (MAC нет в списке), иначе ошибка.
 */
esp_err_t device_registry_get_alias(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN],
                                    char* out_alias,
                                    size_t max_len);

/**
 * Установить/обновить алиас. Добавляет устройство, если MAC не было.
 * @return ESP_OK, ESP_ERR_NO_MEM (список полон), иначе ошибка.
 */
esp_err_t device_registry_set_alias(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN],
                                    const char* alias);

/**
 * Удалить устройство из списка.
 * @return ESP_OK, ESP_ERR_NOT_FOUND (MAC нет в списке), иначе ошибка.
 */
esp_err_t device_registry_remove(const uint8_t mac[DEVICE_REGISTRY_MAC_LEN]);

/**
 * Получить весь список.
 * @param[out] out_array Массив для записей.
 * @param max_count Размер массива.
 * @return Количество записей (0..max_count) или -1 при ошибке.
 */
int device_registry_get_all(device_entry_t* out_array, int max_count);

#ifdef __cplusplus
}
#endif