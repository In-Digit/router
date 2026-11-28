// /home/mrak/projects/ESP-IDF/esp-router2/components/obd_engine/include/obd_engine.h
#pragma once

#include <cstdint>
#include <cstdbool>
#include <string>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"

#include "esp_err.h"
#include "esp_spp_api.h"

/**
 * Движок работы с ELM327 по Bluetooth SPP.
 *
 * Два режима:
 *   - РЕАЛЬНЫЙ (GPIO13 = HIGH): BT SPP, реальный ELM, реальный ЭБУ.
 *   - ЭМУЛЯЦИЯ  (GPIO13 = LOW):  BT/SPP НЕ поднимаются, ELM/ЭБУ не опрашиваются.
 *
 * Семантика соединения (путь A, единый флаг):
 *   _connected = true означает "всё готово": SPP-канал открыт, ELM
 *   сконфигурирован (ATZ/ATE0/ATS0/ATSP0) и проверен через ATRV.
 *   Ставится в самом конце connectWithConfig().
 *   Снимается немедленно в disconnect() вместе с обнулением _spp_handle.
 *
 *   isConnected() возвращает _connected. data_task не опрашивает PID'ы,
 *   пока _connected == false. Это защищает от гонки с obd_reconnect_task,
 *   который в этот момент шлёт ATZ/ATE0/ATRV.
 *
 * Переподключение (послойное):
 *   - Блокирующий коннект НЕ вызывается из data_task.
 *   - obd_reconnect_task периодически вызывает tryReconnectOnce().
 *   - До 3 попыток SPP-переподключения с паузами 5 сек.
 *   - После 3 неудач — полный реинит МОДУЛЯ BT (controller + Bluedroid + SPP)
 *     с отключением brownout на время реинита. WiFi и сеть при этом живут.
 *   - После реинита — пауза 15 сек и снова, до потери пульса.
 *   - Детекция мёртвого соединения — в data_engine (stale > 35 сек).
 *
 * Приём данных от SPP-колбэка — через FreeRTOS Stream Buffer.
 * Это потокобезопасно: колбэк пишет, sendCommand читает, гонки на std::string нет.
 *
 * Параллельные sendCommand из разных задач защищены мьютексом _serial_mutex.
 */
class OBDEngine {
public:
    OBDEngine();

    esp_err_t begin();

    void setEmulationMode(bool enable);
    bool isEmulationMode() const { return _emulation_mode; }

    /**
     * Подключение к ELM327 по MAC (SDP + перебор PIN'ов + конфигурация).
     * В эмуляции — сразу true.
     * При успехе ставит _connected = true в самом конце.
     */
    bool connectWithConfig(const char* macStr, const char* pinStr);

    /**
     * Одна попытка переподключения с учётом backoff.
     * Ретраит, если !_connected.
     * До 3 SPP-попыток с паузами 5 сек, затем полный реинит модуля BT.
     */
    bool tryReconnectOnce();

    /** Отправить AT-команду или PID, дождаться ответа до '>'. */
    std::string sendCommand(const char* cmd, unsigned long timeout_ms = 500);

    /** Запросить PID и распарсить ответ. */
    float readPIDWithTime(const char* pid, unsigned long& elapsedMs, bool& success);

    /**
     * true если ELM готов: SPP открыт И конфигурация прошла.
     * В эмуляции — всегда true.
     */
    bool isConnected() const;

    /**
     * Принудительный разрыв. Обнуляет _spp_handle немедленно.
     * Если идёт коннект (_connecting) — игнорируется.
     */
    void disconnect();

    /** Обновление виртуальной поездки. Вызывать из data_task каждые 50 мс. */
    void updateEmulation();

private:
    // ---- Состояние соединения ----
    bool              _connected;         // всё готово: SPP + конфиг + ATRV
    volatile bool     _connecting;        // идёт попытка коннекта
    bool              _spp_initialized;
    uint32_t          _spp_handle;
    std::string       _lastMac;
    std::string       _lastPin;

    // ---- Backoff ----
    uint8_t           _fail_count;        // счётчик SPP-попыток до реинита
    uint32_t          _next_attempt_ms;

    // ---- Синхронизация с SPP-колбэком ----
    volatile bool     _spp_connect_done;
    volatile bool     _spp_connect_ok;
    StreamBufferHandle_t _spp_rx_stream;  // потокобезопасный приём от колбэка

    // ---- Мьютекс последовательного порта ----
    SemaphoreHandle_t _serial_mutex;

    // ---- Эмуляция ----
    bool              _emulation_mode;

    enum EmuPhase {
        EMU_STOPPED = 0,
        EMU_ACCEL,
        EMU_CRUISE,
        EMU_DECEL,
        EMU_PHASE_COUNT
    };

    EmuPhase          _emu_phase;
    uint32_t          _emu_phase_start_ms;
    uint32_t          _emu_phase_duration_ms;

    float             _emu_speed_kmh;
    float             _emu_rpm;
    float             _emu_coolant_c;
    float             _emu_voltage_v;
    float             _emu_maf_gs;
    float             _emu_lph;
    float             _emu_intake_temp;
    float             _emu_throttle;
    float             _emu_load;

    uint32_t          _emu_last_update_ms;
    uint32_t          _emu_last_gear_change_ms;

    // ---- Внутренние методы ----
    esp_err_t initBluedroid();
    esp_err_t initSpp();
    bool connectToELM327(const char* macStr, const char* userPin);
    bool configureELM327();
    bool testELMConnection();
    bool parseMacAddress(const char* macStr, uint8_t* mac);
    void fullBtReinit();

    float emulatePID(const char* pid);

    static void sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t* param);

    void sppWrite(const uint8_t* data, size_t len);
};