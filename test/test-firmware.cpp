#include "Rak3172.h"
#include <cassert>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <initializer_list>
#include <limits>
#include <string>

std::string consoleOutput;
int log_printf(const char *format, ...)
{
    char buffer[256];
    va_list arguments;
    va_start(arguments, format);
    const int written = std::vsnprintf(buffer, sizeof(buffer), format, arguments);
    va_end(arguments);
    consoleOutput += buffer;
    return written;
}

unsigned long nowMs = 0;
unsigned long millis() { return nowMs; }
void delay(unsigned long duration) { nowMs += duration; }
constexpr unsigned long SD_LOG_INTERVAL = 60000UL;
constexpr bool WIND_SENSOR_ENABLED = true;
constexpr unsigned long WIND_MIN_SAMPLE_INTERVAL_MS = 250UL;
constexpr unsigned long WIFI_CONNECT_TIMEOUT = 20000UL;
constexpr unsigned long WIFI_TIME_RETRY_INTERVAL = 60000UL;
constexpr unsigned long NTP_SYNC_TIMEOUT = 15000UL;
constexpr char WIFI_SSID[] = "test-wifi";
constexpr char WIFI_PASSWORD[] = "";

constexpr int WL_CONNECTED = 3;
constexpr int WIFI_STA = 1;
constexpr int WIFI_OFF = 0;
struct FakeWifi
{
    int connectionStatus = 0;
    int currentMode = WIFI_OFF;
    int begins = 0;
    bool autoReconnect = true;
    int status() const { return connectionStatus; }
    void persistent(bool value) { assert(!value); }
    void mode(int mode)
    {
        currentMode = mode;
        if (mode == WIFI_OFF) { connectionStatus = 0; }
    }
    void setAutoReconnect(bool value) { autoReconnect = value; }
    void begin(const std::string &ssid, const std::string &password)
    {
        assert(ssid == "test-wifi" && password.empty());
        assert(currentMode == WIFI_STA && !autoReconnect);
        ++begins;
    }
} WiFi;

enum SntpStatus { SNTP_SYNC_STATUS_RESET, SNTP_SYNC_STATUS_COMPLETED };
SntpStatus sntpStatus = SNTP_SYNC_STATUS_RESET;
int ntpStarts = 0;
int ntpStops = 0;
void configTime(long offset, int daylight, const char *, const char *, const char *)
{
    assert(WiFi.status() == WL_CONNECTED);
    assert(offset == 28800 && daylight == 0);
    ++ntpStarts;
}
void sntp_set_sync_status(SntpStatus status) { sntpStatus = status; }
SntpStatus sntp_get_sync_status()
{
    const auto status = sntpStatus;
    sntpStatus = SNTP_SYNC_STATUS_RESET;
    return status;
}
void esp_sntp_stop() { ++ntpStops; }
bool getLocalTime(tm *value, uint32_t timeout)
{
    assert(timeout == 0);
    *value = {};
    value->tm_year = 126;
    value->tm_mon = 10;
    value->tm_mday = 13;
    return true;
}

constexpr uint8_t DS3231_ADDRESS = 0x68;
bool rtcPresent = true;
int rtcWrites = 0;
bool i2cDevicePresent(uint8_t address)
{
    assert(address == DS3231_ADDRESS);
    return rtcPresent;
}
bool setDs3231DateTime(const tm &value)
{
    assert(rtcPresent && value.tm_year == 126);
    ++rtcWrites;
    return true;
}

#include "sensor-types.inc"
volatile uint32_t windPulseCount = 0;
uint32_t previousWindPulseCount = 0;
unsigned long previousWindSampleMillis = 0;
int windPulseMux = 0;
void portENTER_CRITICAL(int *) {}
void portEXIT_CRITICAL(int *) {}
constexpr float WIND_SPEED_MS_PER_HZ = 0.0875F;
#include "wind-implementation.inc"

int sensorReads = 0;
SensorReadings readAllSensors()
{
    ++sensorReads;
    delay(60);
    SensorReadings readings;
    readings.sht45 = {29.25F, 71.0F, true, true};
    readings.mcp9808.detected = true;
    readings.windSpeed = readWindSpeed();
    return readings;
}
uint8_t bmeAddress = 0x76;
bool sdLoggingStarted = true;
unsigned long lastSdLog = 0;
unsigned long lastSerialReport = 0;
int sdWrites = 0;
int diagnosticFlushes = 0;
void appendLoRaWanDiagnosticsToSd() { ++diagnosticFlushes; }
bool appendSensorReadingsToSd(const SensorReadings &readings)
{
    assert(readings.windSpeed.valid);
    ++sdWrites;
    delay(5);
    return true;
}

int queuedPayloads = 0;
LoRaWanPayload newestPayload{};
void queueLoRaWanPayload(const LoRaWanPayload &payload)
{
    ++queuedPayloads;
    newestPayload = payload;
}

#include "wifi-implementation.inc"
#include "sampling-implementation.inc"
#include "payload-implementation.inc"
#include "loop-implementation.inc"

void checkTimeSync()
{
    initializeWifi();
    assert(millis() == 0 && WiFi.begins == 1 && ntpStarts == 0);
    nowMs = WIFI_CONNECT_TIMEOUT - 1;
    serviceWifiTimeSync();
    assert(WiFi.currentMode == WIFI_STA);
    ++nowMs;
    serviceWifiTimeSync();
    assert(WiFi.currentMode == WIFI_OFF && rtcWrites == 0);
    nowMs += WIFI_TIME_RETRY_INTERVAL;
    serviceWifiTimeSync();
    assert(WiFi.begins == 2);

    WiFi.connectionStatus = WL_CONNECTED;
    serviceWifiTimeSync();
    assert(ntpStarts == 1 && rtcWrites == 0);
    nowMs += NTP_SYNC_TIMEOUT;
    serviceWifiTimeSync();
    assert(WiFi.currentMode == WIFI_OFF && ntpStops == 1);
    nowMs += WIFI_TIME_RETRY_INTERVAL;
    serviceWifiTimeSync();
    assert(WiFi.begins == 3);

    WiFi.connectionStatus = WL_CONNECTED;
    serviceWifiTimeSync();
    sntpStatus = SNTP_SYNC_STATUS_COMPLETED;
    rtcPresent = false;
    serviceWifiTimeSync();
    assert(WiFi.currentMode == WIFI_OFF && rtcWrites == 0 && ntpStops == 2);
    nowMs += WIFI_TIME_RETRY_INTERVAL;
    serviceWifiTimeSync();
    assert(WiFi.begins == 3);

    rtcPresent = true;
    initializeWifi();
    WiFi.connectionStatus = WL_CONNECTED;
    serviceWifiTimeSync();
    sntpStatus = SNTP_SYNC_STATUS_COMPLETED;
    serviceWifiTimeSync();
    assert(rtcWrites == 1 && WiFi.currentMode == WIFI_OFF && ntpStops == 3);
}

void checkOfflineSampling()
{
    const auto start = nowMs;
    wifiTimeSync = WifiTimeSync::idle;
    wifiTimeSyncStarted = lastSerialReport = lastSdLog = previousWindSampleMillis = start;
    nowMs = start + 29990;
    consoleOutput.clear();
    loop();
    assert(consoleOutput.empty() && sensorReads == 0 && queuedPayloads == 0);

    loop();
    assert(WiFi.status() != WL_CONNECTED && queuedPayloads == 1);
    assert(consoleOutput.find("SHT45") != std::string::npos);
    assert(consoleOutput.find("29.25 C, 71.00 %RH") != std::string::npos);
    assert(consoleOutput.find("CJMCU-9808: reading unavailable") != std::string::npos);
    assert(consoleOutput.find("GY-906") == std::string::npos);
    assert(sensorReads == 1 && sdWrites == 0 && diagnosticFlushes == 0);
    assert(newestPayload[0] == 5 && newestPayload[1] == 0x21);

    nowMs = start + 60000;
    consoleOutput.clear();
    loop();
    assert(WiFi.status() != WL_CONNECTED && queuedPayloads == 2);
    assert(consoleOutput.find("Sensor readings") != std::string::npos);
    assert(sensorReads == 2 && sdWrites == 1 && diagnosticFlushes == 1);

    nowMs = start + 120000;
    loop();
    assert(sensorReads == 3 && sdWrites == 2 && diagnosticFlushes == 2 && queuedPayloads == 3);
    assert(newestPayload[1] == 0x21);
    consoleOutput.clear();
    printSensorReadings({});
    assert(consoleOutput.find("No sensors detected.") != std::string::npos);
}

void checkPayload()
{
    SensorReadings readings;
    readings.sht45 = {29.2F, 71.0F, true};
    readings.mcp9808 = {29.125F, true};
    readings.mlx90614 = {30.25F, 42.5F, true};
    readings.bme280 = {29.5F, 70.5F, 1008.25F, true};
    readings.mpu6050 = {0.125F, -0.25F, 1.0F, -3.5F, 4.25F, 0.0F, 31.75F, true};
    readings.ds3231 = {2026, 11, 13, 14, 15, 16, 28.25F, true, false, true};
    readings.solarRadiation = {1200, 1200.0F, true};
    readings.windSpeed = {42, 30.0F, 1.75F, true};
    const LoRaWanPayload expected{
        0x05, 0x7f, 0x0b, 0x68, 0x1b, 0xbc, 0x0b, 0xd1, 0x10, 0x9a,
        0x0b, 0x86, 0x1b, 0x8a, 0x27, 0x63, 0x00, 0x7d, 0xff, 0x06,
        0x03, 0xe8, 0xfe, 0xa2, 0x01, 0xa9, 0x00, 0x00, 0x0c, 0x67,
        0x2e, 0xe0, 0x00, 0xaf, 0x0b, 0x61,
    };
    assert(buildSensorPayload(readings) == expected);

    readings.sht45 = {-1000.0F, 10000.0F, true};
    readings.mlx90614.valid = false;
    readings.mcp9808.temperatureC = std::numeric_limits<float>::quiet_NaN();
    consoleOutput.clear();
    const auto partial = buildSensorPayload(readings);
    assert(partial[1] == 0x3d);
    assert(partial[2] == 0x80 && partial[3] == 0 && partial[4] == 0xff && partial[5] == 0xff);
    assert(consoleOutput.find("event=payload_field_saturated offset=2") != std::string::npos);
    assert(consoleOutput.find("event=payload_field_saturated offset=4") != std::string::npos);
    assert(partial[6] == 0 && partial[7] == 0 && partial[8] == 0 && partial[9] == 0);
    assert(partial[34] == 0 && partial[35] == 0);

    LoRaWanPayload empty{};
    empty[0] = 5;
    assert(buildSensorPayload({}) == empty);
}

int main()
{
    checkTimeSync();
    checkOfflineSampling();
    checkPayload();
    std::puts("Firmware host checks passed: nonblocking NTP, offline serial/SD sampling, and TTN version-5 payload (ASan/UBSan).");
}
