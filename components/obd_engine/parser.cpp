// /home/mrak/projects/ESP-IDF/esp-router2/components/obd_engine/parser.cpp
#include "parser.h"

#include <cstdlib>
#include <cstring>
#include <cctype>

namespace {

// Замена всех вхождений подстроки. Аналог Arduino String::replace для двух строк.
void replaceAll(std::string& str, const std::string& from, const std::string& to) {
    if (from.empty()) return;
    size_t start = 0;
    while ((start = str.find(from, start)) != std::string::npos) {
        str.replace(start, from.length(), to);
        start += to.length();
    }
}

// Приведение к верхнему регистру. Аналог Arduino String::toUpperCase.
void toUpper(std::string& str) {
    for (char& c : str) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
}

// Обрезка пробелов и \r\n с начала и конца. Аналог Arduino String::trim.
void trimInPlace(std::string& str) {
    size_t first = str.find_first_not_of(" \t\r\n");
    size_t last  = str.find_last_not_of(" \t\r\n");
    if (first == std::string::npos) {
        str.clear();
    } else {
        str = str.substr(first, last - first + 1);
    }
}

} // namespace

float FordFocus2001_Parser::parseELM327Response(const std::string &rawResponse, const std::string &pid) {
    if (!isValidResponse(rawResponse)) return 0.0f;

    // Специальная обработка для ATRV (напряжение).
    // Ответ может быть вида "14.0V", "14.0", "14.0>", с пробелами и т.д.
    if (pid == "ATRV") {
        std::string cleaned = rawResponse;
        replaceAll(cleaned, "V", "");
        replaceAll(cleaned, "v", "");
        replaceAll(cleaned, ">", "");
        trimInPlace(cleaned);
        // Используем strtof для безопасного преобразования.
        char *endptr = nullptr;
        float val = strtof(cleaned.c_str(), &endptr);
        if (endptr == cleaned.c_str()) return 0.0f; // ничего не спарсилось
        return val;
    }

    std::string cleanHex = cleanResponse(rawResponse);
    if (pid.length() < 2) return 0.0f;
    std::string pidCode = pid.substr(2); // "0110" -> "10"
    int dataStart = findDataStart(cleanHex, pidCode);
    if (dataStart == -1) return 0.0f;

    if (pid == "0105" || pid == "010F" || pid == "010D" ||
        pid == "0104" || pid == "0111" || pid == "0106" || pid == "0107") {
        if (static_cast<size_t>(dataStart + 2) <= cleanHex.length()) {
            uint8_t dataByte = parseHexByte(cleanHex, dataStart);
            if (pid == "0105" || pid == "010F") return parseTemperature(dataByte);
            if (pid == "010D") return parseSpeed(dataByte);
            if (pid == "0104" || pid == "0111") return parsePercentage(dataByte);
            if (pid == "0106" || pid == "0107") return parseFuelTrim(dataByte);
        }
    } else if (pid == "010C" || pid == "0110" || pid == "0142") {
        if (static_cast<size_t>(dataStart + 4) <= cleanHex.length()) {
            uint8_t highByte = parseHexByte(cleanHex, dataStart);
            uint8_t lowByte  = parseHexByte(cleanHex, dataStart + 2);
            if (pid == "010C") return parseRPM(highByte, lowByte);
            if (pid == "0110") return parseMAF(highByte, lowByte);
            if (pid == "0142") {
                uint16_t raw = static_cast<uint16_t>((highByte << 8) | lowByte);
                return raw / 1000.0f;
            }
        }
    }
    return 0.0f;
}

float FordFocus2001_Parser::parseTemperature(uint8_t dataByte) {
    return dataByte - 40.0f;
}

float FordFocus2001_Parser::parseSpeed(uint8_t dataByte) {
    return static_cast<float>(dataByte);
}

float FordFocus2001_Parser::parseMAF(uint8_t highByte, uint8_t lowByte) {
    uint16_t raw = static_cast<uint16_t>((highByte << 8) | lowByte);
    return raw / 100.0f;
}

float FordFocus2001_Parser::parseRPM(uint8_t highByte, uint8_t lowByte) {
    uint16_t raw = static_cast<uint16_t>((highByte << 8) | lowByte);
    return raw / 4.0f;
}

float FordFocus2001_Parser::parsePercentage(uint8_t dataByte) {
    return (100.0f * static_cast<float>(dataByte)) / 255.0f;
}

float FordFocus2001_Parser::parseFuelTrim(uint8_t dataByte) {
    return (static_cast<float>(dataByte) - 128.0f) * 0.78125f;
}

bool FordFocus2001_Parser::isValidResponse(const std::string &response) {
    if (response.find("NO DATA") != std::string::npos ||
        response.find("?") != std::string::npos ||
        response.find("UNABLE") != std::string::npos ||
        response.find("ERROR") != std::string::npos) {
        return false;
    }
    return response.length() >= 4;
}

std::string FordFocus2001_Parser::extractDataBytes(const std::string &rawResponse, const std::string &pid) {
    std::string cleanHex = cleanResponse(rawResponse);
    if (pid.length() < 2) return "";
    std::string pidCode = pid.substr(2);
    int dataStart = findDataStart(cleanHex, pidCode);
    if (dataStart == -1) return "";
    int dataLength = (pid == "010C" || pid == "0110" || pid == "0142") ? 4 : 2;
    if (static_cast<size_t>(dataStart + dataLength) <= cleanHex.length()) {
        return cleanHex.substr(static_cast<size_t>(dataStart), static_cast<size_t>(dataLength));
    }
    return "";
}

std::string FordFocus2001_Parser::cleanResponse(const std::string &rawResponse) {
    std::string result = rawResponse;
    replaceAll(result, "SEARCHING...", "");
    replaceAll(result, " ", "");
    replaceAll(result, "\r", "");
    replaceAll(result, "\n", "");
    replaceAll(result, ">", "");
    toUpper(result);
    return result;
}

int FordFocus2001_Parser::findDataStart(const std::string &cleanHex, const std::string &pidCode) {
    std::string pattern = "41" + pidCode;
    size_t pos = cleanHex.find(pattern);
    if (pos != std::string::npos) return static_cast<int>(pos + pattern.length());
    pos = cleanHex.find(pidCode);
    if (pos != std::string::npos) return static_cast<int>(pos + pidCode.length());
    return -1;
}

uint8_t FordFocus2001_Parser::hexCharToByte(char c) {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
    return 0;
}

uint8_t FordFocus2001_Parser::parseHexByte(const std::string &hexStr, int startPos) {
    if (startPos + 2 > static_cast<int>(hexStr.length())) return 0;
    char high = hexStr[static_cast<size_t>(startPos)];
    char low  = hexStr[static_cast<size_t>(startPos + 1)];
    return static_cast<uint8_t>((hexCharToByte(high) << 4) | hexCharToByte(low));
}