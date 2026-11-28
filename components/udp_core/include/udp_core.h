// /home/mrak/projects/ESP-IDF/esp-router2/components/udp_core/include/udp_core.h
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * UDP-транспорт ESP-роутера (порт 5000).
 *
 * TX: пакет 0xAA (телеметрия) на broadcast 255.255.255.255:5000, 4 Гц.
 * RX: приём 0xDD (модули) и 0xBB (команды). Пока только логирование.
 *
 * ФОРМАТ ПАКЕТА 0xAA:
 *   [0]     0xAA
 *   [1]     src = 0x00 (ESP)
 *   [2]     dst = 0xFF (broadcast)
 *   [3]     seq (uint8, 0→255)
 *   [4]     mask_len = 8
 *   [5..12] маска (8 байт, LE побитово)
 *   [13..]  данные, строго по возрастанию битов, LE
 *
 * МАСКА ВСЕГДА ПОЛНАЯ: биты стоят для всех полей. "Нет данных" кодируется
 * сентинелом, а не отсутствием бита. Клиент всегда знает: поле есть,
 * значение — либо число, либо сентинел.
 *
 * СЕНТИНЕЛЫ "НЕТ ДАННЫХ":
 *   uint16 -> 0xFFFF
 *   uint8  -> 0xFF
 *   int8   -> -128 (0x80)
 *   uint64 -> всегда есть (монотонные счётчики)
 *
 * ПОЛЯ (биты маски):
 *   0  rpm                 uint16  как есть                 сентинел 0xFFFF
 *   1  speed               uint8   км/ч                     сентинел 0xFF
 *   2  coolant             uint8   °C + 40                  сентинел 0xFF
 *   3  voltage             uint8   В × 10                   сентинел 0xFF
 *   4  gear                uint8   0..4                     сентинел 0xFF
 *   5  gear_confidence     uint8   0..100                   сентинел 0xFF
 *   6  temp_cabin          int8    °C                       сентинел -128
 *   7  flags               uint8   см. ниже                 всегда есть
 *   8  hum_cabin           uint8   % RH                     сентинел 0xFF
 *   9  temp_outside        int8    °C                       сентинел -128
 *   10 maf                 uint16  г/с × 100                сентинел 0xFFFF
 *   11 timestamp           uint32  uptime ESP, сек          всегда есть
 *   12 hum_outside         uint8   % RH                     сентинел 0xFF
 *   13 temp_glass          int8    °C                       сентинел -128
 *   14 condensation        uint8   0/1                      сентинел 0xFF
 *   15 fuel_rate_lph       uint8   л/ч × 5 (шаг 0.2)        сентинел 0xFF
 *   16 fuel_l100_window    uint8   л/100 × 5 (шаг 0.2)      сентинел 0xFF
 *   17 fuel_l100_avg       uint8   л/100 × 5 (шаг 0.2)      сентинел 0xFF
 *   32 fuel_consumed_ml    uint64  мл                       всегда есть
 *   33 distance_m          uint64  м                        всегда есть
 *   34..63                 резерв
 *
 * flags (бит 7):
 *   0x01  engine running       (rpm > 100)
 *   0x02  ELM connected        (SPP-соединение есть)
 *   0x04  ECU responsive       (был свежий PID от ЭБУ)
 *   0x08  EMULATION MODE       (данные синтетические, GPIO13 = GND)
 *   0x10  ELM stale            (связь есть, но last_elm > 5 сек, только реал)
 *   0xE0  резерв
 *
 * Размер пакета: 13 + 39 = 52 байта (влезает в UDP_PACKET_MAX_SIZE).
 */

#define UDP_PORT             5000
#define UDP_ID_ESP           0x00
#define UDP_ID_BROADCAST     0xFF
#define UDP_PACKET_MAX_SIZE  128

// Сентинелы "нет данных"
#define UDP_SENTINEL_U8      0xFF
#define UDP_SENTINEL_U16     0xFFFF
#define UDP_SENTINEL_I8      ((int8_t)-128)

esp_err_t udp_core_begin(void);
void udp_core_send_stream(void);
void udp_core_process_rx(void);
uint32_t udp_core_get_tx_count(void);
uint32_t udp_core_get_rx_count(void);

#ifdef __cplusplus
}
#endif