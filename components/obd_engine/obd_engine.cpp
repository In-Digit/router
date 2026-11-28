// /home/mrak/projects/ESP-IDF/esp-router2/components/obd_engine/obd_engine.cpp
#include "obd_engine.h"
#include "parser.h"

#include <cstring>
#include <cstdio>
#include <cmath>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"

#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "esp_random.h"

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static const char* TAG = "OBD_ENGINE";

static const char* DEFAULT_ELM_MAC = "00:1D:A5:07:05:17";
static const uint32_t DISCOVERY_TIMEOUT_MS = 10000;
static const uint8_t SPP_ATTEMPTS_BEFORE_FULL_REINIT = 3;
static const uint32_t SPP_RETRY_PAUSE_MS = 5000;
static const uint32_t FULL_REINIT_PAUSE_MS = 15000;

// ---- Константы эмулятора ----
static const float EMU_ACCEL_KMH_PER_SEC    = 2.5f;
static const float EMU_DECEL_KMH_PER_SEC    = 2.0f;
static const float EMU_CRUISE_SPEED_KMH     = 100.0f;
static const uint32_t EMU_CRUISE_DURATION_MS = 45000;
static const float EMU_COOLANT_K            = 0.1f;
static const float EMU_GEAR_SHIFT_PERIOD_MS = 2200.0f;
static const float EMU_GEAR_SHIFT_RPM       = 3800.0f;
static const float EMU_GEAR_DROP_RPM        = 2200.0f;

static OBDEngine* s_instance = nullptr;

static volatile bool s_discovery_done = false;
static volatile bool s_discovery_ok = false;
static uint8_t s_discovered_scn = 0;
static SemaphoreHandle_t s_discovery_mutex = nullptr;

static uint32_t now_ms() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

OBDEngine::OBDEngine()
    : _connected(false)
    , _connecting(false)
    , _spp_initialized(false)
    , _spp_handle(0)
    , _lastMac(DEFAULT_ELM_MAC)
    , _lastPin("")
    , _fail_count(0)
    , _next_attempt_ms(0)
    , _spp_connect_done(false)
    , _spp_connect_ok(false)
    , _spp_rx_stream(nullptr)
    , _serial_mutex(nullptr)
    , _emulation_mode(false)
    , _emu_phase(EMU_STOPPED)
    , _emu_phase_start_ms(0)
    , _emu_phase_duration_ms(0)
    , _emu_speed_kmh(0.0f)
    , _emu_rpm(800.0f)
    , _emu_coolant_c(20.0f)
    , _emu_voltage_v(12.5f)
    , _emu_maf_gs(2.0f)
    , _emu_lph(0.5f)
    , _emu_intake_temp(20.0f)
    , _emu_throttle(0.0f)
    , _emu_load(0.0f)
    , _emu_last_update_ms(0)
    , _emu_last_gear_change_ms(0)
{
    s_instance = this;
    if (s_discovery_mutex == nullptr) {
        s_discovery_mutex = xSemaphoreCreateMutex();
    }
    if (_serial_mutex == nullptr) {
        _serial_mutex = xSemaphoreCreateMutex();
    }
    if (_spp_rx_stream == nullptr) {
        _spp_rx_stream = xStreamBufferCreate(512, 1);
    }
}

void OBDEngine::setEmulationMode(bool enable) {
    _emulation_mode = enable;
    if (enable) {
        uint32_t now = now_ms();
        _emu_phase = EMU_STOPPED;
        _emu_phase_start_ms = now;
        _emu_phase_duration_ms = 4000 + (esp_random() % 8000);
        _emu_speed_kmh = 0.0f;
        _emu_rpm = 800.0f;
        _emu_coolant_c = 20.0f;
        _emu_voltage_v = 14.0f;
        _emu_maf_gs = 2.0f;
        _emu_lph = 0.5f;
        _emu_last_update_ms = now;
        _emu_last_gear_change_ms = now;
        ESP_LOGW(TAG, "Emulation mode enabled (phase=STOPPED, dur=%lu ms)",
                 (unsigned long)_emu_phase_duration_ms);
    } else {
        ESP_LOGI(TAG, "Emulation mode disabled");
    }
}

esp_err_t OBDEngine::begin() {
    if (_emulation_mode) {
        ESP_LOGI(TAG, "Emulation mode: Bluedroid/SPP skipped");
        _spp_initialized = false;
        _connected = true;
        return ESP_OK;
    }
    esp_err_t err = initBluedroid();
    if (err != ESP_OK) return err;
    err = initSpp();
    if (err != ESP_OK) return err;
    _spp_initialized = true;
    ESP_LOGI(TAG, "OBD engine initialized (Bluedroid + SPP)");
    return ESP_OK;
}

esp_err_t OBDEngine::initBluedroid() {
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_bt_controller_init(&bt_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_enable failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_bluedroid_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_enable failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_bt_gap_set_device_name("Fiona-ESP32");

    ESP_LOGI(TAG, "Bluedroid initialized and enabled");
    return ESP_OK;
}

esp_err_t OBDEngine::initSpp() {
    esp_spp_cfg_t spp_cfg = {};
    spp_cfg.mode              = ESP_SPP_MODE_CB;
    spp_cfg.enable_l2cap_ertm = true;
    spp_cfg.tx_buffer_size    = 0;

    esp_err_t err = esp_spp_enhanced_init(&spp_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_spp_enhanced_init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_spp_register_callback(sppCallback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_spp_register_callback failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "SPP initialized (callback mode)");
    return ESP_OK;
}

void OBDEngine::sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t* param) {
    if (!s_instance) return;

    switch (event) {
        case ESP_SPP_INIT_EVT:
            ESP_LOGI(TAG, "SPP init event, status=%d", param->init.status);
            break;

        case ESP_SPP_CL_INIT_EVT:
            ESP_LOGI(TAG, "SPP client init, status=%d handle=%lu",
                     param->cl_init.status, (unsigned long)param->cl_init.handle);
            break;

        case ESP_SPP_DISCOVERY_COMP_EVT: {
            ESP_LOGI(TAG, "SPP discovery complete, status=%d num_scn=%d",
                     param->disc_comp.status, param->disc_comp.scn_num);
            if (xSemaphoreTake(s_discovery_mutex, portMAX_DELAY) == pdTRUE) {
                s_discovery_done = true;
                if (param->disc_comp.status == ESP_SPP_SUCCESS &&
                    param->disc_comp.scn_num > 0) {
                    s_discovered_scn = param->disc_comp.scn[0];
                    s_discovery_ok = true;
                    ESP_LOGI(TAG, "Discovered SCN=%d", s_discovered_scn);
                } else {
                    s_discovery_ok = false;
                    ESP_LOGW(TAG, "Discovery failed or no SCN found");
                }
                xSemaphoreGive(s_discovery_mutex);
            }
            break;
        }

        case ESP_SPP_OPEN_EVT:
            ESP_LOGI(TAG, "SPP open, handle=%lu status=%d",
                     (unsigned long)param->open.handle, param->open.status);
            s_instance->_spp_handle = param->open.handle;
            s_instance->_spp_connect_ok = (param->open.status == ESP_SPP_SUCCESS);
            s_instance->_spp_connect_done = true;
            // _connected здесь НЕ ставится. Только в конце connectWithConfig.
            break;

        case ESP_SPP_CLOSE_EVT:
            ESP_LOGW(TAG, "SPP closed, handle=%lu", (unsigned long)param->close.handle);
            s_instance->_spp_handle = 0;
            s_instance->_connected = false;
            s_instance->_spp_connect_ok = false;
            s_instance->_spp_connect_done = true;
            break;

        case ESP_SPP_DATA_IND_EVT:
            if (param->data_ind.len > 0 && param->data_ind.data != nullptr) {
                if (s_instance->_spp_rx_stream != nullptr) {
                    xStreamBufferSend(s_instance->_spp_rx_stream,
                                      param->data_ind.data,
                                      param->data_ind.len, 0);
                }
            }
            break;

        case ESP_SPP_WRITE_EVT:
            break;

        case ESP_SPP_CONG_EVT:
            break;

        default:
            break;
    }
}

bool OBDEngine::connectWithConfig(const char* macStr, const char* pinStr) {
    if (_emulation_mode) {
        _connected = true;
        ESP_LOGI(TAG, "Emulation: virtual connection established");
        return true;
    }

    if (macStr && strlen(macStr) > 0) _lastMac = macStr;
    if (pinStr) _lastPin = pinStr;

    if (_spp_handle != 0) {
        ESP_LOGW(TAG, "Stale SPP handle %lu, disconnecting first",
                 (unsigned long)_spp_handle);
        esp_spp_disconnect(_spp_handle);
        vTaskDelay(pdMS_TO_TICKS(500));
        _spp_handle = 0;
        _connected = false;
    }

    if (!connectToELM327(_lastMac.c_str(), _lastPin.c_str())) {
        ESP_LOGW(TAG, "Connection to ELM failed");
        return false;
    }
    if (!configureELM327()) {
        ESP_LOGW(TAG, "ELM configuration failed");
        _connected = false;
        if (_spp_handle != 0) {
            esp_spp_disconnect(_spp_handle);
            _spp_handle = 0;
        }
        return false;
    }
    if (!testELMConnection()) {
        ESP_LOGW(TAG, "ELM not responding to ATRV");
        _connected = false;
        if (_spp_handle != 0) {
            esp_spp_disconnect(_spp_handle);
            _spp_handle = 0;
        }
        return false;
    }

    _connected = true;
    ESP_LOGI(TAG, "ELM connected and verified via ATRV");
    return true;
}

bool OBDEngine::connectToELM327(const char* macStr, const char* userPin) {
    uint8_t mac[6];
    if (!parseMacAddress(macStr, mac)) {
        ESP_LOGW(TAG, "Invalid MAC, using default");
        if (!parseMacAddress(DEFAULT_ELM_MAC, mac)) return false;
    }

    _spp_connect_done = false;
    _spp_connect_ok = false;

    if (xSemaphoreTake(s_discovery_mutex, portMAX_DELAY) == pdTRUE) {
        s_discovery_done = false;
        s_discovery_ok = false;
        s_discovered_scn = 0;
        xSemaphoreGive(s_discovery_mutex);
    }

    ESP_LOGI(TAG, "Starting SDP discovery for MAC %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    esp_err_t err = esp_spp_start_discovery(mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_spp_start_discovery failed: %s", esp_err_to_name(err));
        return false;
    }

    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(DISCOVERY_TIMEOUT_MS);
    while (!s_discovery_done && (xTaskGetTickCount() - start) < timeout_ticks) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    bool disc_ok = false;
    uint8_t scn = 0;
    if (xSemaphoreTake(s_discovery_mutex, portMAX_DELAY) == pdTRUE) {
        disc_ok = s_discovery_ok;
        scn = s_discovered_scn;
        xSemaphoreGive(s_discovery_mutex);
    }

    if (!disc_ok || scn == 0) {
        ESP_LOGE(TAG, "Service discovery failed or no SCN found");
        return false;
    }

    ESP_LOGI(TAG, "Using discovered SCN=%d", scn);

    const char* pins[] = {"0000", userPin, "1234", "", nullptr};
    int pinCount = 0;
    while (pins[pinCount] != nullptr) pinCount++;

    for (int i = 0; i < pinCount; i++) {
        const char* pin = pins[i];
        if (pin == nullptr) continue;
        if (strlen(pin) == 0 && i > 0) continue;

        ESP_LOGI(TAG, "Attempt %d with PIN '%s' (SCN=%d)", i + 1, pin, scn);

        if (strlen(pin) > 0) {
            esp_bt_pin_code_t pin_code;
            memset(pin_code, 0, sizeof(pin_code));
            size_t pin_len = strlen(pin);
            if (pin_len > sizeof(pin_code)) pin_len = sizeof(pin_code);
            memcpy(pin_code, pin, pin_len);
            esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED,
                               (uint8_t)pin_len, pin_code);
        }

        esp_spp_sec_t sec_mask = (i == 0) ? ESP_SPP_SEC_NONE : ESP_SPP_SEC_AUTHENTICATE;
        esp_spp_role_t role = ESP_SPP_ROLE_MASTER;

        err = esp_spp_connect(sec_mask, role, scn, mac);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_spp_connect failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        const TickType_t open_timeout = pdMS_TO_TICKS(10000);
        start = xTaskGetTickCount();
        while (!_spp_connect_done && (xTaskGetTickCount() - start) < open_timeout) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        if (_spp_connect_done && _spp_connect_ok) {
            ESP_LOGI(TAG, "Connected on attempt %d (PIN '%s')", i + 1, pin);
            vTaskDelay(pdMS_TO_TICKS(1000));
            return true;
        }

        if (_spp_handle != 0) {
            esp_spp_disconnect(_spp_handle);
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGE(TAG, "All connection attempts failed");
    return false;
}

bool OBDEngine::tryReconnectOnce() {
    if (_emulation_mode) return false;
    if (_connected) return false;
    if (_connecting) return false;

    uint32_t now = now_ms();
    if (now < _next_attempt_ms) return false;

    _connecting = true;
    ESP_LOGI(TAG, "Reconnect attempt (SPP fail_count=%u)", (unsigned)_fail_count);

    bool ok = connectWithConfig(_lastMac.c_str(), _lastPin.c_str());
    _connecting = false;

    if (ok) {
        _fail_count = 0;
        _next_attempt_ms = 0;
        ESP_LOGI(TAG, "Reconnected successfully");
        return true;
    }

    _fail_count++;

    if (_fail_count < SPP_ATTEMPTS_BEFORE_FULL_REINIT) {
        _next_attempt_ms = now_ms() + SPP_RETRY_PAUSE_MS;
        ESP_LOGW(TAG, "SPP reconnect failed (%u/%u), next in %lu s",
                 (unsigned)_fail_count,
                 (unsigned)SPP_ATTEMPTS_BEFORE_FULL_REINIT,
                 (unsigned long)(SPP_RETRY_PAUSE_MS / 1000u));
    } else {
        ESP_LOGW(TAG, "%u SPP attempts failed — full BT module reinit",
                 (unsigned)SPP_ATTEMPTS_BEFORE_FULL_REINIT);
        fullBtReinit();
        _fail_count = 0;
        _next_attempt_ms = now_ms() + FULL_REINIT_PAUSE_MS;
        ESP_LOGW(TAG, "Next attempt in %lu s",
                 (unsigned long)(FULL_REINIT_PAUSE_MS / 1000u));
    }

    return false;
}

void OBDEngine::fullBtReinit() {
    ESP_LOGW(TAG, "Full BT module reinitialization...");

    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    if (_spp_handle != 0) {
        esp_spp_disconnect(_spp_handle);
        _spp_handle = 0;
    }
    _connected = false;
    _spp_connect_done = false;
    _spp_connect_ok = false;

    esp_err_t err;

    err = esp_spp_deinit();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_spp_deinit: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    err = esp_bluedroid_disable();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bluedroid_disable: %s", esp_err_to_name(err));
    err = esp_bluedroid_deinit();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bluedroid_deinit: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    err = esp_bt_controller_disable();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bt_controller_disable: %s", esp_err_to_name(err));
    err = esp_bt_controller_deinit();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bt_controller_deinit: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&bt_cfg);
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bt_controller_init: %s", esp_err_to_name(err));
    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bt_controller_enable: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    err = esp_bluedroid_init();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bluedroid_init: %s", esp_err_to_name(err));
    err = esp_bluedroid_enable();
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_bluedroid_enable: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    esp_spp_cfg_t spp_cfg = {};
    spp_cfg.mode              = ESP_SPP_MODE_CB;
    spp_cfg.enable_l2cap_ertm = true;
    spp_cfg.tx_buffer_size    = 0;
    err = esp_spp_enhanced_init(&spp_cfg);
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_spp_enhanced_init: %s", esp_err_to_name(err));
    err = esp_spp_register_callback(sppCallback);
    if (err != ESP_OK) ESP_LOGE(TAG, "esp_spp_register_callback: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(500));

    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 1);

    ESP_LOGI(TAG, "BT module reinitialized");
}

bool OBDEngine::configureELM327() {
    std::string response = sendCommand("ATZ", 2000);
    if (response.find("ELM327") == std::string::npos &&
        response.find("ELM") == std::string::npos) {
        ESP_LOGW(TAG, "ATZ response does not contain 'ELM': %s", response.c_str());
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    sendCommand("ATE0", 500);
    vTaskDelay(pdMS_TO_TICKS(50));

    sendCommand("ATS0", 500);
    vTaskDelay(pdMS_TO_TICKS(50));

    sendCommand("ATSP0", 500);

    ESP_LOGI(TAG, "ELM configured (ATE0, ATS0, ATSP0)");
    return true;
}

bool OBDEngine::testELMConnection() {
    std::string response = sendCommand("ATRV", 1000);
    if (response.empty()) {
        ESP_LOGW(TAG, "ATRV: empty response");
        return false;
    }

    float voltage = FordFocus2001_Parser::parseELM327Response(response, "ATRV");
    if (voltage < 8.0f || voltage > 16.0f) {
        ESP_LOGW(TAG, "ATRV: invalid voltage %.1f (raw: %s)", voltage, response.c_str());
        return false;
    }

    ESP_LOGI(TAG, "ELM alive, battery voltage: %.1f V", voltage);
    return true;
}

std::string OBDEngine::sendCommand(const char* cmd, unsigned long timeout_ms) {
    // Проверяем только _spp_handle: канал открыт.
    // _connected означает "всё готово", но configureELM327 шлёт команды
    // ДО того, как _connected станет true. Поэтому проверка _connected здесь ошибочна.
    if (_spp_handle == 0) {
        ESP_LOGW(TAG, "sendCommand: not connected");
        return "";
    }
    if (_serial_mutex == nullptr || _spp_rx_stream == nullptr) {
        return "";
    }
    if (xSemaphoreTake(_serial_mutex, portMAX_DELAY) != pdTRUE) {
        ESP_LOGW(TAG, "sendCommand: mutex take failed");
        return "";
    }

    // Повторная проверка под мьютексом: пока ждали, мог произойти disconnect.
    if (_spp_handle == 0) {
        xSemaphoreGive(_serial_mutex);
        ESP_LOGW(TAG, "sendCommand: connection lost while waiting for mutex");
        return "";
    }

    {
        uint8_t tmp[64];
        while (xStreamBufferReceive(_spp_rx_stream, tmp, sizeof(tmp), 0) > 0) {
            // discard
        }
    }

    std::string full_cmd = std::string(cmd) + "\r";
    sppWrite(reinterpret_cast<const uint8_t*>(full_cmd.c_str()), full_cmd.length());

    std::string response;
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

    while ((xTaskGetTickCount() - start) < timeout_ticks) {
        uint8_t byte = 0;
        size_t received = xStreamBufferReceive(_spp_rx_stream, &byte, 1, pdMS_TO_TICKS(10));
        if (received == 1) {
            response += static_cast<char>(byte);
            if (byte == '>') break;
        }
    }

    xSemaphoreGive(_serial_mutex);
    return response;
}

void OBDEngine::sppWrite(const uint8_t* data, size_t len) {
    if (_spp_handle == 0) return;
    esp_spp_write(_spp_handle, static_cast<int>(len), const_cast<uint8_t*>(data));
}

float OBDEngine::readPIDWithTime(const char* pid, unsigned long& elapsedMs, bool& success) {
    elapsedMs = 0;
    success = false;

    if (_emulation_mode) {
        elapsedMs = 5;
        success = true;
        return emulatePID(pid);
    }

    if (!_connected) return 0.0f;

    unsigned long start = xTaskGetTickCount() * portTICK_PERIOD_MS;
    std::string response = sendCommand(pid, 500);
    elapsedMs = (xTaskGetTickCount() * portTICK_PERIOD_MS) - start;

    if (response.empty()) return 0.0f;

    float value = FordFocus2001_Parser::parseELM327Response(response, pid);
    success = true;
    return value;
}

bool OBDEngine::isConnected() const {
    if (_emulation_mode) return true;
    return _connected;
}

void OBDEngine::disconnect() {
    if (_emulation_mode) {
        ESP_LOGW(TAG, "disconnect ignored: emulation mode");
        return;
    }
    if (_connecting) {
        ESP_LOGW(TAG, "disconnect ignored: connecting in progress");
        return;
    }

    _connected = false;
    if (_spp_handle != 0) {
        esp_spp_disconnect(_spp_handle);
        _spp_handle = 0;
    }
}

bool OBDEngine::parseMacAddress(const char* macStr, uint8_t* mac) {
    if (!macStr || strlen(macStr) == 0) return false;
    int parts[6];
    int n = sscanf(macStr, "%02x:%02x:%02x:%02x:%02x:%02x",
                   &parts[0], &parts[1], &parts[2],
                   &parts[3], &parts[4], &parts[5]);
    if (n != 6) return false;
    for (int i = 0; i < 6; i++) {
        mac[i] = static_cast<uint8_t>(parts[i]);
    }
    return true;
}

void OBDEngine::updateEmulation() {
    if (!_emulation_mode) return;

    uint32_t now = now_ms();
    float dt_sec = 0.05f;
    if (_emu_last_update_ms != 0) {
        dt_sec = (float)(now - _emu_last_update_ms) / 1000.0f;
        if (dt_sec > 0.5f) dt_sec = 0.5f;
        if (dt_sec < 0.01f) dt_sec = 0.01f;
    }
    _emu_last_update_ms = now;

    switch (_emu_phase) {
        case EMU_STOPPED:
            if ((now - _emu_phase_start_ms) >= _emu_phase_duration_ms) {
                _emu_phase = EMU_ACCEL;
                _emu_phase_start_ms = now;
                _emu_phase_duration_ms = 0;
                _emu_last_gear_change_ms = now;
                ESP_LOGI(TAG, "EMU phase -> ACCEL");
            }
            break;
        case EMU_ACCEL:
            if (_emu_speed_kmh >= EMU_CRUISE_SPEED_KMH) {
                _emu_speed_kmh = EMU_CRUISE_SPEED_KMH;
                _emu_phase = EMU_CRUISE;
                _emu_phase_start_ms = now;
                _emu_phase_duration_ms = EMU_CRUISE_DURATION_MS;
                ESP_LOGI(TAG, "EMU phase -> CRUISE");
            }
            break;
        case EMU_CRUISE:
            if ((now - _emu_phase_start_ms) >= _emu_phase_duration_ms) {
                _emu_phase = EMU_DECEL;
                _emu_phase_start_ms = now;
                _emu_phase_duration_ms = 0;
                ESP_LOGI(TAG, "EMU phase -> DECEL");
            }
            break;
        case EMU_DECEL:
            if (_emu_speed_kmh <= 0.0f) {
                _emu_speed_kmh = 0.0f;
                _emu_phase = EMU_STOPPED;
                _emu_phase_start_ms = now;
                _emu_phase_duration_ms = 4000 + (esp_random() % 8000);
                ESP_LOGI(TAG, "EMU phase -> STOPPED (dur=%lu ms)",
                         (unsigned long)_emu_phase_duration_ms);
            }
            break;
        default:
            break;
    }

    switch (_emu_phase) {
        case EMU_STOPPED: {
            float t = (float)now / 1000.0f;
            _emu_rpm = 800.0f + 30.0f * sinf(t * 2.0f * M_PI * 0.3f);
            _emu_speed_kmh = 0.0f;
            break;
        }
        case EMU_ACCEL: {
            _emu_speed_kmh += EMU_ACCEL_KMH_PER_SEC * dt_sec;
            if (_emu_speed_kmh > EMU_CRUISE_SPEED_KMH) {
                _emu_speed_kmh = EMU_CRUISE_SPEED_KMH;
            }
            float base_rpm = 800.0f + _emu_speed_kmh * 35.0f;
            if (base_rpm > 5500.0f) base_rpm = 5500.0f;

            if (base_rpm > EMU_GEAR_SHIFT_RPM) {
                uint32_t since = now - _emu_last_gear_change_ms;
                if ((float)since > EMU_GEAR_SHIFT_PERIOD_MS) {
                    _emu_last_gear_change_ms = now;
                    since = 0;
                }
                float progress = (float)since / EMU_GEAR_SHIFT_PERIOD_MS;
                if (progress > 1.0f) progress = 1.0f;
                _emu_rpm = EMU_GEAR_DROP_RPM +
                           (base_rpm - EMU_GEAR_DROP_RPM) * progress;
            } else {
                _emu_rpm = base_rpm;
                _emu_last_gear_change_ms = now;
            }
            break;
        }
        case EMU_CRUISE: {
            float t = (float)now / 1000.0f;
            _emu_speed_kmh = EMU_CRUISE_SPEED_KMH + 1.5f * sinf(t * 2.0f * M_PI * 0.05f);
            _emu_rpm = 2600.0f + 300.0f * sinf(t * 2.0f * M_PI * 0.2f);
            break;
        }
        case EMU_DECEL: {
            _emu_speed_kmh -= EMU_DECEL_KMH_PER_SEC * dt_sec;
            if (_emu_speed_kmh < 0.0f) _emu_speed_kmh = 0.0f;
            _emu_rpm = 800.0f + _emu_speed_kmh * 20.0f;
            if (_emu_rpm < 800.0f) _emu_rpm = 800.0f;
            break;
        }
        default:
            break;
    }

    float target_coolant;
    if (_emu_speed_kmh < 5.0f) {
        target_coolant = 100.0f;
    } else if (_emu_speed_kmh > 80.0f) {
        target_coolant = 90.0f;
    } else {
        target_coolant = 95.0f;
    }
    _emu_coolant_c += (target_coolant - _emu_coolant_c) * EMU_COOLANT_K * dt_sec;
    if (_emu_coolant_c > 125.0f) _emu_coolant_c = 125.0f;
    if (_emu_coolant_c < 20.0f) _emu_coolant_c = 20.0f;

    _emu_maf_gs = (_emu_rpm / 800.0f) * 1.8f + 0.5f;
    _emu_lph = _emu_maf_gs * 0.32653f;
    _emu_voltage_v = 14.0f + 0.3f * sinf((float)now * 0.0005f);
    _emu_intake_temp = 20.0f + (_emu_coolant_c - 20.0f) * 0.3f;
    _emu_load = (_emu_rpm / 5500.0f) * 100.0f;
    if (_emu_load > 100.0f) _emu_load = 100.0f;
    _emu_throttle = _emu_load * 0.8f;
}

float OBDEngine::emulatePID(const char* pid) {
    if (strcmp(pid, "010C") == 0) return _emu_rpm;
    if (strcmp(pid, "010D") == 0) return _emu_speed_kmh;
    if (strcmp(pid, "0110") == 0) return _emu_maf_gs;
    if (strcmp(pid, "0105") == 0) return _emu_coolant_c;
    if (strcmp(pid, "ATRV") == 0) return _emu_voltage_v;
    if (strcmp(pid, "010F") == 0) return _emu_intake_temp;
    if (strcmp(pid, "0111") == 0) return _emu_throttle;
    if (strcmp(pid, "0104") == 0) return _emu_load;
    return 0.0f;
}



