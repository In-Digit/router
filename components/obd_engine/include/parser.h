// /home/mrak/projects/ESP-IDF/esp-router2/components/obd_engine/include/parser.h
#pragma once

#include <string>
#include <cstdint>

/**
 * Парсер ответов ELM327 для Ford Focus 2001 (2.0 AT).
 *
 * Портирован 1:1 из Arduino-прошивки (FordFocus2001_Parser).
 * Логика парсинга не изменена — только типы String -> std::string.
 * Класс оставлен C++ (не C), потому что использует строковые методы,
 * близкие к Arduino String. obd_engine тоже будет C++.
 */
class FordFocus2001_Parser {
public:
    static float parseELM327Response(const std::string& rawResponse, const std::string& pid);
    static float parseTemperature(uint8_t dataByte);
    static float parseSpeed(uint8_t dataByte);
    static float parseMAF(uint8_t highByte, uint8_t lowByte);
    static float parseRPM(uint8_t highByte, uint8_t lowByte);
    static float parsePercentage(uint8_t dataByte);
    static float parseFuelTrim(uint8_t dataByte);
    static bool isValidResponse(const std::string& response);
    static std::string extractDataBytes(const std::string& rawResponse, const std::string& pid);
    static uint8_t hexCharToByte(char c);
    static uint8_t parseHexByte(const std::string& hexStr, int startPos);

private:
    static std::string cleanResponse(const std::string& rawResponse);
    static int findDataStart(const std::string& cleanHex, const std::string& pidCode);
};