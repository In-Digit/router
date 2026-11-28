// /home/mrak/projects/ESP-IDF/esp-router2/components/udp_core/udp_core.c
#include "udp_core.h"

#include <string.h>
#include <math.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "telemetry.h"

static const char* TAG = "UDP_CORE";

// Порог stale для бита 4 flags (совпадает с fuel_counter)
#define ELM_STALE_THRESHOLD_MS 5000

// ---------------------------------------------------------------------------
// Состояние модуля
// ---------------------------------------------------------------------------

static int      s_tx_sock = -1;
static int      s_rx_sock = -1;
static struct sockaddr_in s_broadcast_addr;

static uint8_t  s_seq = 0;
static uint32_t s_tx_count = 0;
static uint32_t s_rx_count = 0;
static uint64_t s_start_us = 0;

// ---------------------------------------------------------------------------
// Утилиты
// ---------------------------------------------------------------------------

static inline void set_bit(uint8_t* mask, int bit) {
    mask[bit / 8] = (uint8_t)(mask[bit / 8] | (uint8_t)(1u << (bit % 8)));
}

static inline void append_u8(uint8_t* buf, size_t* pos, uint8_t v) {
    buf[(*pos)++] = v;
}

static inline void append_i8(uint8_t* buf, size_t* pos, int8_t v) {
    buf[(*pos)++] = (uint8_t)v;
}

static inline void append_u16(uint8_t* buf, size_t* pos, uint16_t v) {
    buf[(*pos)++] = (uint8_t)(v & 0xFF);
    buf[(*pos)++] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void append_u32(uint8_t* buf, size_t* pos, uint32_t v) {
    buf[(*pos)++] = (uint8_t)(v & 0xFF);
    buf[(*pos)++] = (uint8_t)((v >> 8) & 0xFF);
    buf[(*pos)++] = (uint8_t)((v >> 16) & 0xFF);
    buf[(*pos)++] = (uint8_t)((v >> 24) & 0xFF);
}

static inline void append_u64(uint8_t* buf, size_t* pos, uint64_t v) {
    for (int i = 0; i < 8; i++) {
        buf[(*pos)++] = (uint8_t)((v >> (i * 8)) & 0xFF);
    }
}

// Округление float до uint с шагом step и клампом в uint8 (сентинел 0xFF при переполнении)
static inline uint8_t encode_u8_scaled(float value, float scale, uint8_t sentinel) {
    float scaled = value * scale + 0.5f;
    if (scaled < 0.0f) scaled = 0.0f;
    if (scaled >= 254.0f) return sentinel;   // 0xFF зарезервирован
    return (uint8_t)scaled;
}

// ---------------------------------------------------------------------------
// Инициализация
// ---------------------------------------------------------------------------

esp_err_t udp_core_begin(void) {
    s_start_us = esp_timer_get_time();

    s_tx_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_tx_sock < 0) {
        ESP_LOGE(TAG, "TX socket failed: errno %d", errno);
        return ESP_FAIL;
    }

    int broadcast_enable = 1;
    if (setsockopt(s_tx_sock, SOL_SOCKET, SO_BROADCAST,
                   &broadcast_enable, sizeof(broadcast_enable)) < 0) {
        ESP_LOGE(TAG, "SO_BROADCAST failed: errno %d", errno);
        close(s_tx_sock);
        s_tx_sock = -1;
        return ESP_FAIL;
    }

    memset(&s_broadcast_addr, 0, sizeof(s_broadcast_addr));
    s_broadcast_addr.sin_family      = AF_INET;
    s_broadcast_addr.sin_port        = htons(UDP_PORT);
    s_broadcast_addr.sin_addr.s_addr = htonl(INADDR_BROADCAST);

    s_rx_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_rx_sock < 0) {
        ESP_LOGE(TAG, "RX socket failed: errno %d", errno);
        close(s_tx_sock);
        s_tx_sock = -1;
        return ESP_FAIL;
    }

    struct sockaddr_in rx_addr;
    memset(&rx_addr, 0, sizeof(rx_addr));
    rx_addr.sin_family      = AF_INET;
    rx_addr.sin_port        = htons(UDP_PORT);
    rx_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(s_rx_sock, (struct sockaddr*)&rx_addr, sizeof(rx_addr)) < 0) {
        ESP_LOGE(TAG, "RX bind failed: errno %d", errno);
        close(s_tx_sock);
        close(s_rx_sock);
        s_tx_sock = -1;
        s_rx_sock = -1;
        return ESP_FAIL;
    }

    struct timeval tv;
    tv.tv_sec  = 0;
    tv.tv_usec = 100000;
    setsockopt(s_rx_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ESP_LOGI(TAG, "UDP core ready (TX broadcast :%d, RX bind :%d)", UDP_PORT, UDP_PORT);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// TX: пакет 0xAA (полная маска, сентинелы для "нет данных")
// ---------------------------------------------------------------------------

void udp_core_send_stream(void) {
    if (s_tx_sock < 0) return;

    // ---- Снимок телеметрии ----
    bool     valid_rpm              = false;
    uint16_t rpm                    = 0;
    bool     valid_speed            = false;
    uint8_t  speed                  = 0;
    bool     valid_coolant          = false;
    int8_t   coolant                = 0;
    bool     valid_voltage          = false;
    float    voltage                = 0.0f;
    bool     valid_maf              = false;
    float    maf                    = 0.0f;

    uint64_t fuel_ml                = 0;
    uint64_t dist_m                 = 0;

    bool     valid_fuel_rate_lph    = false;
    float    fuel_rate_lph          = 0.0f;
    bool     valid_fuel_l100_window = false;
    float    fuel_l100_window       = 0.0f;
    bool     valid_fuel_l100_avg    = false;
    float    fuel_l100_avg          = 0.0f;

    bool     valid_gear             = false;
    uint8_t  gear                   = 0;
    uint8_t  gear_confidence        = 0;

    bool     valid_temp_cabin       = false;
    int8_t   temp_cabin             = 0;
    bool     valid_hum_cabin        = false;
    uint8_t  hum_cabin              = 0;
    bool     valid_temp_outside     = false;
    int8_t   temp_outside           = 0;
    bool     valid_hum_outside      = false;
    uint8_t  hum_outside            = 0;
    bool     valid_temp_glass       = false;
    int8_t   temp_glass             = 0;
    bool     valid_condensation     = false;
    bool     condensation           = false;

    bool     elm_connected          = false;
    bool     obd_responsive         = false;
    bool     emulation_mode         = false;
    uint32_t last_elm_ms            = 0;

    if (telemetry_lock(10)) {
        telemetry_t* t = telemetry_get();
        valid_rpm              = t->valid_rpm;
        rpm                    = t->rpm;
        valid_speed            = t->valid_speed;
        speed                  = t->speed_kmh;
        valid_coolant          = t->valid_coolant;
        coolant                = t->coolant_c;
        valid_voltage          = t->valid_voltage;
        voltage                = t->voltage_v;
        valid_maf              = t->valid_maf;
        maf                    = t->maf_gs;

        fuel_ml                = t->fuel_consumed_ml;
        dist_m                 = t->distance_m;

        valid_fuel_rate_lph    = t->valid_fuel_rate_lph;
        fuel_rate_lph          = t->fuel_rate_lph;
        valid_fuel_l100_window = t->valid_fuel_l100_window;
        fuel_l100_window       = t->fuel_l100_window;
        valid_fuel_l100_avg    = t->valid_fuel_l100_avg;
        fuel_l100_avg          = t->fuel_l100_avg;

        valid_gear             = t->valid_gear;
        gear                   = t->gear;
        gear_confidence        = t->gear_confidence;

        valid_temp_cabin       = t->valid_temp_cabin;
        temp_cabin             = t->temp_cabin_c;
        valid_hum_cabin        = t->valid_hum_cabin;
        hum_cabin              = t->hum_cabin_pct;
        valid_temp_outside     = t->valid_temp_outside;
        temp_outside           = t->temp_outside_c;
        valid_hum_outside      = t->valid_hum_outside;
        hum_outside            = t->hum_outside_pct;
        valid_temp_glass       = t->valid_temp_glass;
        temp_glass             = t->temp_glass_c;
        valid_condensation     = t->valid_condensation;
        condensation           = t->condensation;

        elm_connected          = t->elm_connected;
        obd_responsive         = t->obd_responsive;
        emulation_mode         = t->emulation_mode;
        last_elm_ms            = t->last_elm_response_ms;
        telemetry_unlock();
    }

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    // ---- Сборка пакета ----
    uint8_t buf[UDP_PACKET_MAX_SIZE];
    memset(buf, 0, sizeof(buf));

    size_t pos = 0;
    append_u8(buf, &pos, 0xAA);
    append_u8(buf, &pos, UDP_ID_ESP);
    append_u8(buf, &pos, UDP_ID_BROADCAST);
    append_u8(buf, &pos, s_seq++);
    append_u8(buf, &pos, 8);

    size_t mask_pos = pos;
    pos += 8;
    uint8_t* mask = &buf[mask_pos];

    // ---- Данные строго по возрастанию битов ----

    // Бит 0: rpm
    set_bit(mask, 0);
    append_u16(buf, &pos, valid_rpm ? rpm : UDP_SENTINEL_U16);

    // Бит 1: speed
    set_bit(mask, 1);
    append_u8(buf, &pos, valid_speed ? speed : UDP_SENTINEL_U8);

    // Бит 2: coolant (+40)
    set_bit(mask, 2);
    if (valid_coolant) {
        int v = (int)coolant + 40;
        if (v < 0) v = 0;
        if (v > 254) v = 254;
        append_u8(buf, &pos, (uint8_t)v);
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 3: voltage (×10)
    set_bit(mask, 3);
    if (valid_voltage) {
        append_u8(buf, &pos, encode_u8_scaled(voltage, 10.0f, UDP_SENTINEL_U8));
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 4: gear
    set_bit(mask, 4);
    append_u8(buf, &pos, valid_gear ? gear : UDP_SENTINEL_U8);

    // Бит 5: gear_confidence
    set_bit(mask, 5);
    append_u8(buf, &pos, valid_gear ? gear_confidence : UDP_SENTINEL_U8);

    // Бит 6: temp_cabin
    set_bit(mask, 6);
    append_i8(buf, &pos, valid_temp_cabin ? temp_cabin : UDP_SENTINEL_I8);

    // Бит 7: flags
    set_bit(mask, 7);
    {
        uint8_t flags = 0;
        if (valid_rpm && rpm > 100) flags |= 0x01;
        if (elm_connected)          flags |= 0x02;
        if (obd_responsive)         flags |= 0x04;
        if (emulation_mode)         flags |= 0x08;
        if (!emulation_mode && elm_connected && last_elm_ms != 0 &&
            (now_ms - last_elm_ms) > ELM_STALE_THRESHOLD_MS) {
            flags |= 0x10;
        }
        append_u8(buf, &pos, flags);
    }

    // Бит 8: hum_cabin
    set_bit(mask, 8);
    append_u8(buf, &pos, valid_hum_cabin ? hum_cabin : UDP_SENTINEL_U8);

    // Бит 9: temp_outside
    set_bit(mask, 9);
    append_i8(buf, &pos, valid_temp_outside ? temp_outside : UDP_SENTINEL_I8);

    // Бит 10: maf (×100)
    set_bit(mask, 10);
    if (valid_maf) {
        uint16_t v = (uint16_t)(maf * 100.0f + 0.5f);
        if (v == UDP_SENTINEL_U16) v = UDP_SENTINEL_U16 - 1;
        append_u16(buf, &pos, v);
    } else {
        append_u16(buf, &pos, UDP_SENTINEL_U16);
    }

    // Бит 11: timestamp (uptime сек)
    set_bit(mask, 11);
    {
        uint32_t uptime_s = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000000ULL);
        append_u32(buf, &pos, uptime_s);
    }

    // Бит 12: hum_outside
    set_bit(mask, 12);
    append_u8(buf, &pos, valid_hum_outside ? hum_outside : UDP_SENTINEL_U8);

    // Бит 13: temp_glass
    set_bit(mask, 13);
    append_i8(buf, &pos, valid_temp_glass ? temp_glass : UDP_SENTINEL_I8);

    // Бит 14: condensation (0/1)
    set_bit(mask, 14);
    if (valid_condensation) {
        append_u8(buf, &pos, condensation ? 1 : 0);
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 15: fuel_rate_lph (×5, шаг 0.2)
    set_bit(mask, 15);
    if (valid_fuel_rate_lph) {
        append_u8(buf, &pos, encode_u8_scaled(fuel_rate_lph, 5.0f, UDP_SENTINEL_U8));
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 16: fuel_l100_window (×5)
    set_bit(mask, 16);
    if (valid_fuel_l100_window) {
        append_u8(buf, &pos, encode_u8_scaled(fuel_l100_window, 5.0f, UDP_SENTINEL_U8));
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 17: fuel_l100_avg (×5)
    set_bit(mask, 17);
    if (valid_fuel_l100_avg) {
        append_u8(buf, &pos, encode_u8_scaled(fuel_l100_avg, 5.0f, UDP_SENTINEL_U8));
    } else {
        append_u8(buf, &pos, UDP_SENTINEL_U8);
    }

    // Бит 32: fuel_consumed_ml (всегда есть)
    set_bit(mask, 32);
    append_u64(buf, &pos, fuel_ml);

    // Бит 33: distance_m (всегда есть)
    set_bit(mask, 33);
    append_u64(buf, &pos, dist_m);

    // ---- Отправка ----
    int sent = sendto(s_tx_sock, buf, pos, 0,
                      (struct sockaddr*)&s_broadcast_addr,
                      sizeof(s_broadcast_addr));
    if (sent < 0) {
        ESP_LOGW(TAG, "sendto failed: errno %d", errno);
        return;
    }

    s_tx_count++;

    if (s_tx_count <= 5 || (s_tx_count % 100) == 0) {
        ESP_LOGI(TAG, "TX #%lu: len=%d, mask=[%02X %02X %02X %02X %02X %02X %02X %02X]",
                 (unsigned long)s_tx_count, sent,
                 mask[0], mask[1], mask[2], mask[3],
                 mask[4], mask[5], mask[6], mask[7]);
    }
}

// ---------------------------------------------------------------------------
// RX: 0xDD и 0xBB
// ---------------------------------------------------------------------------

void udp_core_process_rx(void) {
    if (s_rx_sock < 0) return;

    uint8_t buf[UDP_PACKET_MAX_SIZE];
    struct sockaddr_in src_addr;
    socklen_t src_len = sizeof(src_addr);

    int len = recvfrom(s_rx_sock, buf, sizeof(buf), 0,
                       (struct sockaddr*)&src_addr, &src_len);
    if (len < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGW(TAG, "recvfrom failed: errno %d", errno);
        }
        return;
    }
    if (len < 1) return;

    char src_ip[16];
    snprintf(src_ip, sizeof(src_ip), "%s", inet_ntoa(src_addr.sin_addr));

    switch (buf[0]) {
        case 0xDD:
            s_rx_count++;
            ESP_LOGI(TAG, "RX 0xDD from %s:%d len=%d (module data, not processed yet)",
                     src_ip, ntohs(src_addr.sin_port), len);
            break;
        case 0xBB:
            s_rx_count++;
            ESP_LOGI(TAG, "RX 0xBB from %s:%d len=%d (command, not processed yet)",
                     src_ip, ntohs(src_addr.sin_port), len);
            break;
        case 0xAA:
            ESP_LOGW(TAG, "RX 0xAA from %s:%d len=%d (unexpected, ESP is source)",
                     src_ip, ntohs(src_addr.sin_port), len);
            break;
        default:
            ESP_LOGW(TAG, "RX unknown magic 0x%02X from %s:%d len=%d",
                     buf[0], src_ip, ntohs(src_addr.sin_port), len);
            break;
    }
}

uint32_t udp_core_get_tx_count(void) {
    return s_tx_count;
}

uint32_t udp_core_get_rx_count(void) {
    return s_rx_count;
}