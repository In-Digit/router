// /home/mrak/projects/ESP-IDF/esp-router2/components/wifi_ap/include/wifi_ap.h
#pragma once

#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Поднять Fiona-Net SoftAP (ESP-IDF, не Arduino).
 *
 * Перенесено из esp-router (Роутер 1.0) почти 1:1.
 * Изменения:
 *   - DHCP-пул .2–.9 (ESP не дружит с >8 клиентами);
 *   - monitor_task убран (переехал в main, чтобы следить за всеми задачами).
 *
 * Блокирующий вызов: возвращается после того, как:
 *   - Wi-Fi AP запущен,
 *   - DHCP-пул переконфигурирован на .2–.9,
 *   - запущено мигание LED.
 *
 * @return ESP_OK при успехе.
 */
esp_err_t wifi_ap_init(void);

/** Получить netif AP-интерфейса (может вернуть NULL до wifi_ap_init). */
esp_netif_t* wifi_ap_get_netif(void);

#ifdef __cplusplus
}
#endif