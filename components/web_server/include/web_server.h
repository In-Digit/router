// /home/mrak/projects/ESP-IDF/esp-router2/components/web_server/include/web_server.h
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * HTTP-сервер Fiona-Net (порт 80).
 *
 * Отдаёт:
 *   /            — приборка (index.html);
 *   /admin.html  — админка (admin.html);
 *   /api/telemetry — JSON с сырой телеметрией (rpm/speed/coolant/voltage/maf/counters);
 *   /api/devices — JSON со списком клиентов (MAC/IP/alias/connected_sec);
 *   /api/alias   — POST {mac, alias} -> обновить alias в device_registry.
 *
 * Требует: wifi_ap_init(), device_registry_begin(), udp_core_begin().
 * Обычно вызывается из main после udp_core_begin.
 */
esp_err_t web_server_init(void);

#ifdef __cplusplus
}
#endif