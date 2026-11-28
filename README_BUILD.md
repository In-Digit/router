<!-- /home/mrak/projects/ESP-IDF/esp-router2/README_BUILD.md -->
# esp-router2 — сборка и первый запуск

## 1. Окружение

- Kubuntu 26.04
- ESP-IDF 5.4: `/home/mrak/.espressif/v5.4/esp-idf`
- VS Code + расширение ESP-IDF

Перед сборкой в терминале:
```bash
. /home/mrak/.espressif/v5.4/esp-idf/export.sh
cd /home/mrak/projects/ESP-IDF/esp-router2
```

## 2. Первая сборка

```bash
# Цель — ESP32 (классический, не S3/C3)
idf.py set-target esp32

# Если sdkconfig уже был — удали и пересоздай
rm -f sdkconfig

idf.py build
```

Если сборка падает — смотри `build/log/...` или вывод `idf.py build` в терминале.

## 3. Прошивка

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```
(замени `/dev/ttyUSB0` на свой порт: `ls /dev/ttyUSB*`).

## 4. Что проверить при первом запуске в машине

Логи идут в `idf.py monitor`. Ищи по тегам:

| Тег | Что означает | Норма |
|---|---|---|
| `OBD_ENGINE` | Коннект к ELM | `ELM connected and verified via ATRV` |
| `OBD_ENGINE` | `ATRV` | `ELM alive, battery voltage: 12.x V` |
| `WIFI_AP` | AP | `SoftAP 'Fiona-net' up, channel 6` |
| `UDP_CORE` | TX | `TX #1: len=...` (первые 5 пакетов) |
| `DATA_ENGINE` | PID'ы | (нет логов на каждый PID — только при ошибках) |
| `FUEL_COUNTER` | NVS | `Saved to NVS: fuel=... ml, dist=... m` (раз в 60 сек) |
| `MAIN` | heap | `Free heap (internal): ... UDP TX=... RX=...` (раз в 60 сек) |

### Если ELM не коннектится

- Проверь, что ELM327 включён (питание от OBD-разъёма).
- Лог `OBD_ENGINE` покажет, на каком PIN'е упал: `Attempt 1 with PIN '0000'` → `Attempt 2...`.
- Если все попытки упали — `All connection attempts failed`. `reconnectIfNeeded()` попробует снова через 30 сек.

### Если ELM коннектится, но PID'ы молчат

- Это нормально, если мотор выключен. `ATRV` отвечает, PID'ы — нет.
- Заведи мотор. `last_obd_response_ms` начнёт обновляться. В админке (`/admin.html`) индикатор OBD станет зелёным.

### Если Wi-Fi не поднимается

- Лог `WIFI_AP`: `AP started`, `SoftAP 'Fiona-net' up`.
- Проверь, что `CONFIG_BT_CLASSIC_ENABLED=y` и `CONFIG_SW_COEXIST_ENABLE=y` в `sdkconfig` (не только в `.defaults`).
- Если AP упал с ошибкой `wifi_init_ap failed` — скорее всего, не хватило памяти. Уменьши `CONFIG_ESP_MAIN_TASK_STACK_SIZE` до 6144 или отключи `CONFIG_BT_BLE_ENABLED` (мы его уже отключили).

## 5. Диагностика через браузер

- Приборка: `http://192.168.4.1/`
- Админка: `http://192.168.4.1/admin.html`

В админке видно:
- ELM: OK / DOWN
- OBD (ЭБУ): OK / WAIT
- UDP TX / RX (счётчики)
- Fuel / Dist (монотонные счётчики)
- Список клиентов (MAC, IP, alias, время подключения)

## 6. Если что-то не так — куда смотреть

1. **`idf.py monitor`** — основной источник.
2. **`/api/telemetry`** в браузере — JSON с текущими значениями.
3. **`/api/devices`** — список клиентов + диагностика UDP.

## 7. Известные ограничения

- **Сглаживание на ESP отсутствует** — по ТЗ. Ноут интерполирует.
- **Эмуляция отсутствует** — тестируем на реальном ELM.
- **`0xCC` (карта устройств) не шлётся** — добавим, когда `device_registry` будет отдавать карту (отдельная итерация).
- **`0xBB` (команды) только логируются** — обработка команд будет позже.