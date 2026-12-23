#include <Arduino.h>
#include <esp32-hal-log.h>
#include <Wire.h>
#include <WiFi.h>
#include <SPI.h>
#include <SD.h>
#include <time.h>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <esp_sntp.h>

#include "Rak3172.h"

// Copy include/secrets.example.h to include/secrets.h for local settings.
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef CAPSTONE_WIFI_SSID
#define CAPSTONE_WIFI_SSID "SunwayEdu-MainCampus"
#endif
#ifndef CAPSTONE_WIFI_PASSWORD
#define CAPSTONE_WIFI_PASSWORD ""
#endif

// ESP32 GPIO5  (TX) -> RS485 module RX-I (receiver input)
// ESP32 GPIO4  (RX) <- RS485 module TX-O (transmitter output)
// ESP32 GPIO6 (RTS) -> RS485 module RTS/direction input
// All sensors share GPIO9 (SDA) and GPIO8 (SCL).
constexpr int RS485_RX_PIN = 4;
constexpr int RS485_TX_PIN = 5;
constexpr int RS485_RTS_PIN = 6;
constexpr int WIND_SPEED_PIN = 7;
constexpr bool WIND_SENSOR_ENABLED = true; // Set false for boards without the pulse-output sensor.
constexpr int SDA_PIN = 9;
constexpr int SCL_PIN = 8;
constexpr int SD_CS_PIN = 10;
constexpr int SD_MOSI_PIN = 12;
constexpr int SD_SCK_PIN = 11;
constexpr int SD_MISO_PIN = 13;
constexpr uint32_t SD_SPI_FREQUENCY = 400000U;
constexpr unsigned long SD_LOG_INTERVAL = 60000UL;
constexpr char SD_LOG_PATH[] = "/sensor_readings.csv";
bool sdInitialized = false;
bool sdLoggingStarted = false;
unsigned long lastSdLog = 0;
unsigned long lastSerialReport = 0;

HardwareSerial RS485(2);

constexpr uint8_t SHT45_ADDRESS = 0x44;
constexpr uint8_t MCP9808_ADDRESS = 0x18; // CJMCU-9808: A0/A1/A2 to GND
constexpr uint8_t MLX90614_ADDRESS = 0x5A; // GY-906
constexpr uint8_t DS3231_ADDRESS = 0x68;

// DS3231 is fixed at 0x68. Connect MPU-6050 AD0 to 3.3 V to select 0x69.
constexpr uint8_t MPU6050_ADDRESS = 0x69;

constexpr char WIFI_SSID[] = CAPSTONE_WIFI_SSID;
constexpr char WIFI_PASSWORD[] = CAPSTONE_WIFI_PASSWORD;
constexpr unsigned long WIFI_CONNECT_TIMEOUT = 20000UL;
constexpr unsigned long WIFI_TIME_RETRY_INTERVAL = 60000UL;
constexpr unsigned long NTP_SYNC_TIMEOUT = 15000UL;

// Common factory settings for Modbus RTU solar-radiation transmitters.
// Change these four constants to match the label/manual for your exact sensor.
constexpr uint32_t SOLAR_MODBUS_BAUD = 4800;
constexpr uint8_t SOLAR_MODBUS_ADDRESS = 0x01;
constexpr uint16_t SOLAR_RADIATION_REGISTER = 0x0000;
constexpr float SOLAR_RADIATION_WM2_PER_COUNT = 1.0F;
constexpr uint8_t RS485_RTS_TRANSMIT_LEVEL = HIGH;
constexpr uint32_t RS485_RESPONSE_TIMEOUT = 750U;
// Datasheet: 20 pulses/s = 1.75 m/s, therefore 1 Hz = 0.0875 m/s.
constexpr float WIND_SPEED_MS_PER_HZ = 0.0875F;
constexpr uint32_t WIND_MIN_PULSE_INTERVAL_US = 250U;
constexpr unsigned long WIND_MIN_SAMPLE_INTERVAL_MS = 250UL;

struct Sht45Reading
{
    float temperatureC = 0.0F;
    float humidityPercent = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct Mcp9808Reading
{
    float temperatureC = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct Mlx90614Reading
{
    float ambientTemperatureC = 0.0F;
    float objectTemperatureC = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct Bme280Reading
{
    float temperatureC = 0.0F;
    float humidityPercent = 0.0F;
    float pressureHpa = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct Mpu6050Reading
{
    float accelerationXG = 0.0F;
    float accelerationYG = 0.0F;
    float accelerationZG = 0.0F;
    float gyroXDps = 0.0F;
    float gyroYDps = 0.0F;
    float gyroZDps = 0.0F;
    float temperatureC = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct Ds3231Reading
{
    uint16_t year = 0;
    uint8_t month = 0;
    uint8_t day = 0;
    uint8_t hour = 0;
    uint8_t minute = 0;
    uint8_t second = 0;
    float temperatureC = 0.0F;
    bool timeValid = false;
    bool oscillatorStopped = true;
    bool valid = false;
    bool detected = false;
};

struct SolarRadiationReading
{
    uint16_t rawValue = 0;
    float irradianceWm2 = 0.0F;
    bool valid = false;
    bool detected = false;
};

struct WindSpeedReading
{
    uint32_t pulseCount = 0;
    float sampleDurationSeconds = 0.0F;
    float speedMs = 0.0F;
    bool valid = false;
};

struct SensorReadings
{
    Sht45Reading sht45;
    Mcp9808Reading mcp9808;
    Mlx90614Reading mlx90614;
    Bme280Reading bme280;
    Mpu6050Reading mpu6050;
    Ds3231Reading ds3231;
    SolarRadiationReading solarRadiation;
    WindSpeedReading windSpeed;
};

struct Bme280Calibration
{
    uint16_t t1 = 0;
    int16_t t2 = 0;
    int16_t t3 = 0;
    uint16_t p1 = 0;
    int16_t p2 = 0;
    int16_t p3 = 0;
    int16_t p4 = 0;
    int16_t p5 = 0;
    int16_t p6 = 0;
    int16_t p7 = 0;
    int16_t p8 = 0;
    int16_t p9 = 0;
    uint8_t h1 = 0;
    int16_t h2 = 0;
    uint8_t h3 = 0;
    int16_t h4 = 0;
    int16_t h5 = 0;
    int8_t h6 = 0;
};

Bme280Calibration bmeCalibration;
uint8_t bmeAddress = 0;
bool i2cBusInitialized = false;
bool bmeInitialized = false;
bool mpuInitialized = false;
bool mcpInitialized = false;
volatile uint32_t windPulseCount = 0;
volatile uint32_t windLastPulseMicros = 0;
uint32_t previousWindPulseCount = 0;
unsigned long previousWindSampleMillis = 0;
portMUX_TYPE windPulseMux = portMUX_INITIALIZER_UNLOCKED;

// SD card adapter over SPI
bool initializeSdCard()
{
    sdInitialized = false;
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);
    pinMode(SD_MISO_PIN, INPUT_PULLUP);
    SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    delay(100); // Allow the adapter/card supply to settle before mounting.
    if (!SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQUENCY))
    {
        log_printf("SD card mount failed at 400 kHz; check power, CS/MOSI/SCK/MISO wiring and card seating.\n");
        return false;
    }

    const uint8_t cardType = SD.cardType();
    if (cardType == CARD_NONE)
    {
        log_printf("No SD card detected.\n");
        SD.end();
        return false;
    }

    const char *typeName = cardType == CARD_MMC ? "MMC" :
        cardType == CARD_SD ? "SDSC" :
        cardType == CARD_SDHC ? "SDHC" : "Unknown";
    log_printf("SD card ready: %s, %llu MB\n", typeName,
                  static_cast<unsigned long long>(SD.cardSize() / (1024ULL * 1024ULL)));
    sdInitialized = true;
    return true;
}

// Generic I2C helpers
bool i2cDevicePresent(uint8_t address)
{
    if (!i2cBusInitialized)
    {
        return false;
    }

    // An address-only transmission lets Wire probe for an ACK.
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

bool i2cWriteRegister(uint8_t address, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool i2cReadRegisters(
    uint8_t address,
    uint8_t startRegister,
    uint8_t *data,
    size_t length
)
{
    Wire.beginTransmission(address);
    Wire.write(startRegister);
    const uint8_t selectionResult = Wire.endTransmission(false);
    if (selectionResult != 0)
    {
        log_printf("I2C 0x%02X register 0x%02X selection failed (Wire error %u)\n",
                   static_cast<unsigned>(address), static_cast<unsigned>(startRegister),
                   static_cast<unsigned>(selectionResult));
        return false;
    }

    const size_t received = Wire.requestFrom(address, length, true);
    if (received != length)
    {
        while (Wire.available())
        {
            Wire.read();
        }
        log_printf("I2C 0x%02X register 0x%02X read failed (%u of %u bytes)\n",
                   static_cast<unsigned>(address), static_cast<unsigned>(startRegister),
                   static_cast<unsigned>(received), static_cast<unsigned>(length));
        return false;
    }

    for (size_t i = 0; i < length; ++i)
    {
        data[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

uint16_t readLeU16(const uint8_t *data)
{
    return static_cast<uint16_t>(data[0]) |
           (static_cast<uint16_t>(data[1]) << 8U);
}

int16_t readLeI16(const uint8_t *data)
{
    return static_cast<int16_t>(readLeU16(data));
}

int16_t readBeI16(const uint8_t *data)
{
    const uint16_t value =
        (static_cast<uint16_t>(data[0]) << 8U) | data[1];
    return static_cast<int16_t>(value);
}

int16_t signExtend12(uint16_t value)
{
    if ((value & 0x0800U) != 0U)
    {
        value |= 0xF000U;
    }
    return static_cast<int16_t>(value);
}

// SHT45
uint8_t calculateSht45Crc(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFF;
    for (size_t byteIndex = 0; byteIndex < length; ++byteIndex)
    {
        crc ^= data[byteIndex];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80U)
                ? static_cast<uint8_t>((crc << 1U) ^ 0x31U)
                : static_cast<uint8_t>(crc << 1U);
        }
    }
    return crc;
}

Sht45Reading readSht45()
{
    Sht45Reading reading;
    reading.detected = i2cDevicePresent(SHT45_ADDRESS);
    if (!reading.detected)
    {
        return reading;
    }

    Wire.beginTransmission(SHT45_ADDRESS);
    Wire.write(0xFD);
    if (Wire.endTransmission() != 0)
    {
        return reading;
    }

    delay(10);
    uint8_t response[6];
    const size_t received =
        Wire.requestFrom(SHT45_ADDRESS, sizeof(response), true);
    if (received != sizeof(response))
    {
        while (Wire.available())
        {
            Wire.read();
        }
        return reading;
    }

    for (uint8_t &value : response)
    {
        value = static_cast<uint8_t>(Wire.read());
    }
    if (
        calculateSht45Crc(response, 2) != response[2] ||
        calculateSht45Crc(response + 3, 2) != response[5]
    )
    {
        return reading;
    }

    const uint16_t rawTemperature =
        (static_cast<uint16_t>(response[0]) << 8U) | response[1];
    const uint16_t rawHumidity =
        (static_cast<uint16_t>(response[3]) << 8U) | response[4];
    reading.temperatureC =
        -45.0F + 175.0F * static_cast<float>(rawTemperature) / 65535.0F;
    reading.humidityPercent =
        -6.0F + 125.0F * static_cast<float>(rawHumidity) / 65535.0F;
    reading.humidityPercent = constrain(reading.humidityPercent, 0.0F, 100.0F);
    reading.valid = true;
    return reading;
}

// CJMCU-9808 / MCP9808
bool initializeMcp9808()
{
    mcpInitialized = false;
    uint8_t manufacturerId[2];
    uint8_t deviceId[2];
    if (
        !i2cReadRegisters(MCP9808_ADDRESS, 0x06, manufacturerId, 2) ||
        manufacturerId[0] != 0x00 || manufacturerId[1] != 0x54 ||
        !i2cReadRegisters(MCP9808_ADDRESS, 0x07, deviceId, 2) ||
        deviceId[0] != 0x04
    )
    {
        return false;
    }

    // Configuration is 16-bit, MSB first: continuous conversion, alert disabled.
    Wire.beginTransmission(MCP9808_ADDRESS);
    Wire.write(0x01);
    Wire.write(0x00);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0 ||
        !i2cWriteRegister(MCP9808_ADDRESS, 0x08, 0x03))
    {
        return false;
    }
    // 0.0625 C resolution takes 250 ms nominally; allow the first conversion.
    delay(300);
    mcpInitialized = true;
    return true;
}

Mcp9808Reading readMcp9808()
{
    Mcp9808Reading reading;
    reading.detected = i2cDevicePresent(MCP9808_ADDRESS);
    if (!reading.detected || (!mcpInitialized && !initializeMcp9808()))
    {
        mcpInitialized = false;
        return reading;
    }

    uint8_t rawData[2];
    if (!i2cReadRegisters(MCP9808_ADDRESS, 0x05, rawData, sizeof(rawData)))
    {
        mcpInitialized = false;
        return reading;
    }
    const uint16_t raw =
        (static_cast<uint16_t>(rawData[0]) << 8U) | rawData[1];
    // Bits 15..13 are alert flags; bit 12 is the temperature sign.
    reading.temperatureC = static_cast<float>(raw & 0x0FFFU) / 16.0F;
    if ((raw & 0x1000U) != 0U)
    {
        reading.temperatureC -= 256.0F;
    }
    reading.valid = true;
    return reading;
}

// GY-906 / MLX90614
uint8_t calculateMlx90614Pec(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80U)
                ? static_cast<uint8_t>((crc << 1U) ^ 0x07U)
                : static_cast<uint8_t>(crc << 1U);
        }
    }
    return crc;
}

bool readMlx90614Temperature(uint8_t command, float &temperatureC)
{
    uint8_t response[3];
    if (!i2cReadRegisters(MLX90614_ADDRESS, command, response, sizeof(response)))
    {
        return false;
    }

    const uint8_t pecInput[] = {
        static_cast<uint8_t>(MLX90614_ADDRESS << 1U),
        command,
        static_cast<uint8_t>((MLX90614_ADDRESS << 1U) | 1U),
        response[0], response[1]
    };
    if (calculateMlx90614Pec(pecInput, sizeof(pecInput)) != response[2])
    {
        return false;
    }

    const uint16_t raw =
        static_cast<uint16_t>(response[0]) |
        (static_cast<uint16_t>(response[1]) << 8U);
    if ((raw & 0x8000U) != 0U)
    {
        return false;
    }
    temperatureC = static_cast<float>(raw) * 0.02F - 273.15F;
    return true;
}

Mlx90614Reading readMlx90614()
{
    Mlx90614Reading reading;
    reading.detected = i2cDevicePresent(MLX90614_ADDRESS);
    if (!reading.detected)
    {
        return reading;
    }

    const bool ambientValid =
        readMlx90614Temperature(0x06, reading.ambientTemperatureC);
    const bool objectValid =
        readMlx90614Temperature(0x07, reading.objectTemperatureC);
    reading.valid = ambientValid && objectValid;
    return reading;
}

// BME280
bool initializeBme280()
{
    bmeInitialized = false;
    bmeAddress = 0;
    const uint8_t candidates[] = {0x76, 0x77};
    for (uint8_t candidate : candidates)
    {
        uint8_t chipId = 0;
        if (i2cDevicePresent(candidate) &&
            i2cReadRegisters(candidate, 0xD0, &chipId, 1) && chipId == 0x60)
        {
            bmeAddress = candidate;
            break;
        }
    }
    if (bmeAddress == 0)
    {
        return false;
    }

    uint8_t calibration1[26];
    uint8_t calibration2[7];
    if (
        !i2cReadRegisters(bmeAddress, 0x88, calibration1, sizeof(calibration1)) ||
        !i2cReadRegisters(bmeAddress, 0xE1, calibration2, sizeof(calibration2))
    )
    {
        return false;
    }

    bmeCalibration.t1 = readLeU16(calibration1 + 0);
    bmeCalibration.t2 = readLeI16(calibration1 + 2);
    bmeCalibration.t3 = readLeI16(calibration1 + 4);
    bmeCalibration.p1 = readLeU16(calibration1 + 6);
    bmeCalibration.p2 = readLeI16(calibration1 + 8);
    bmeCalibration.p3 = readLeI16(calibration1 + 10);
    bmeCalibration.p4 = readLeI16(calibration1 + 12);
    bmeCalibration.p5 = readLeI16(calibration1 + 14);
    bmeCalibration.p6 = readLeI16(calibration1 + 16);
    bmeCalibration.p7 = readLeI16(calibration1 + 18);
    bmeCalibration.p8 = readLeI16(calibration1 + 20);
    bmeCalibration.p9 = readLeI16(calibration1 + 22);
    bmeCalibration.h1 = calibration1[25];
    bmeCalibration.h2 = readLeI16(calibration2 + 0);
    bmeCalibration.h3 = calibration2[2];
    bmeCalibration.h4 = signExtend12(
        (static_cast<uint16_t>(calibration2[3]) << 4U) |
        (calibration2[4] & 0x0FU)
    );
    bmeCalibration.h5 = signExtend12(
        (static_cast<uint16_t>(calibration2[5]) << 4U) |
        (calibration2[4] >> 4U)
    );
    bmeCalibration.h6 = static_cast<int8_t>(calibration2[6]);
    bmeInitialized = i2cWriteRegister(bmeAddress, 0xF2, 0x01);
    return bmeInitialized;
}

Bme280Reading readBme280()
{
    Bme280Reading reading;
    if (bmeInitialized && !i2cDevicePresent(bmeAddress))
    {
        bmeInitialized = false;
        return reading;
    }
    const bool ready = bmeInitialized || initializeBme280();
    reading.detected = bmeAddress != 0;
    if (!ready)
    {
        return reading;
    }

    // Temperature x1, pressure x1, forced mode. Humidity x1 was set above.
    if (!i2cWriteRegister(bmeAddress, 0xF4, 0x25))
    {
        bmeInitialized = false;
        return reading;
    }
    delay(10);
    const unsigned long start = millis();
    while (millis() - start < 100UL)
    {
        uint8_t status = 0;
        if (!i2cReadRegisters(bmeAddress, 0xF3, &status, 1))
        {
            bmeInitialized = false;
            return reading;
        }
        if ((status & 0x08U) == 0U)
        {
            break;
        }
        delay(2);
    }

    uint8_t rawData[8];
    if (!i2cReadRegisters(bmeAddress, 0xF7, rawData, sizeof(rawData)))
    {
        bmeInitialized = false;
        return reading;
    }
    const int32_t rawPressure =
        (static_cast<int32_t>(rawData[0]) << 12) |
        (static_cast<int32_t>(rawData[1]) << 4) | (rawData[2] >> 4);
    const int32_t rawTemperature =
        (static_cast<int32_t>(rawData[3]) << 12) |
        (static_cast<int32_t>(rawData[4]) << 4) | (rawData[5] >> 4);
    const int32_t rawHumidity =
        (static_cast<int32_t>(rawData[6]) << 8) | rawData[7];

    int32_t tVar1 =
        (((rawTemperature >> 3) -
          (static_cast<int32_t>(bmeCalibration.t1) << 1)) *
         bmeCalibration.t2) >> 11;
    int32_t tVar2 =
        (((((rawTemperature >> 4) - bmeCalibration.t1) *
           ((rawTemperature >> 4) - bmeCalibration.t1)) >> 12) *
         bmeCalibration.t3) >> 14;
    const int32_t fineTemperature = tVar1 + tVar2;
    const int32_t temperatureCentiDegrees =
        (fineTemperature * 5 + 128) >> 8;

    int64_t pVar1 = static_cast<int64_t>(fineTemperature) - 128000LL;
    int64_t pVar2 = pVar1 * pVar1 * bmeCalibration.p6;
    pVar2 += (pVar1 * bmeCalibration.p5) << 17;
    pVar2 += static_cast<int64_t>(bmeCalibration.p4) << 35;
    pVar1 =
        ((pVar1 * pVar1 * bmeCalibration.p3) >> 8) +
        ((pVar1 * bmeCalibration.p2) << 12);
    pVar1 = (((1LL << 47) + pVar1) * bmeCalibration.p1) >> 33;
    if (pVar1 == 0)
    {
        return reading;
    }
    int64_t pressure = 1048576LL - rawPressure;
    pressure = (((pressure << 31) - pVar2) * 3125LL) / pVar1;
    pVar1 =
        (static_cast<int64_t>(bmeCalibration.p9) *
         (pressure >> 13) * (pressure >> 13)) >> 25;
    pVar2 =
        (static_cast<int64_t>(bmeCalibration.p8) * pressure) >> 19;
    pressure =
        ((pressure + pVar1 + pVar2) >> 8) +
        (static_cast<int64_t>(bmeCalibration.p7) << 4);

    int32_t humidity = fineTemperature - 76800;
    humidity =
        (((((rawHumidity << 14) -
            (static_cast<int32_t>(bmeCalibration.h4) << 20) -
            (static_cast<int32_t>(bmeCalibration.h5) * humidity)) + 16384) >> 15) *
          (((((((humidity * bmeCalibration.h6) >> 10) *
                (((humidity * bmeCalibration.h3) >> 11) + 32768)) >> 10) +
              2097152) * bmeCalibration.h2 + 8192) >> 14));
    humidity = humidity -
        (((((humidity >> 15) * (humidity >> 15)) >> 7) *
          bmeCalibration.h1) >> 4);
    if (humidity < 0)
    {
        humidity = 0;
    }
    else if (humidity > 419430400)
    {
        humidity = 419430400;
    }

    reading.temperatureC = temperatureCentiDegrees / 100.0F;
    reading.pressureHpa = static_cast<float>(pressure) / 25600.0F;
    reading.humidityPercent = static_cast<float>(humidity >> 12) / 1024.0F;
    reading.valid = true;
    return reading;
}

// MPU-6050
bool initializeMpu6050()
{
    mpuInitialized = false;
    uint8_t whoAmI = 0;
    if (
        !i2cReadRegisters(MPU6050_ADDRESS, 0x75, &whoAmI, 1) ||
        (whoAmI & 0x7EU) != 0x68U
    )
    {
        return false;
    }
    mpuInitialized =
        i2cWriteRegister(MPU6050_ADDRESS, 0x6B, 0x01) &&
        i2cWriteRegister(MPU6050_ADDRESS, 0x1A, 0x03) &&
        i2cWriteRegister(MPU6050_ADDRESS, 0x1B, 0x00) &&
        i2cWriteRegister(MPU6050_ADDRESS, 0x1C, 0x00);
    delay(10);
    return mpuInitialized;
}

Mpu6050Reading readMpu6050()
{
    Mpu6050Reading reading;
    reading.detected = i2cDevicePresent(MPU6050_ADDRESS);
    if (!reading.detected || (!mpuInitialized && !initializeMpu6050()))
    {
        mpuInitialized = false;
        return reading;
    }
    uint8_t rawData[14];
    if (!i2cReadRegisters(MPU6050_ADDRESS, 0x3B, rawData, sizeof(rawData)))
    {
        mpuInitialized = false;
        return reading;
    }

    reading.accelerationXG = readBeI16(rawData + 0) / 16384.0F;
    reading.accelerationYG = readBeI16(rawData + 2) / 16384.0F;
    reading.accelerationZG = readBeI16(rawData + 4) / 16384.0F;
    reading.temperatureC = readBeI16(rawData + 6) / 340.0F + 36.53F;
    reading.gyroXDps = readBeI16(rawData + 8) / 131.0F;
    reading.gyroYDps = readBeI16(rawData + 10) / 131.0F;
    reading.gyroZDps = readBeI16(rawData + 12) / 131.0F;
    reading.valid = true;
    return reading;
}

// DS3231
uint8_t bcdToDecimal(uint8_t value)
{
    return static_cast<uint8_t>(((value >> 4U) * 10U) + (value & 0x0FU));
}

uint8_t decimalToBcd(uint8_t value)
{
    return static_cast<uint8_t>(((value / 10U) << 4U) | (value % 10U));
}

bool setDs3231DateTime(const tm &dateTime)
{
    const int year = dateTime.tm_year + 1900;
    const int month = dateTime.tm_mon + 1;
    if (year < 2000 || year > 2199 || month < 1 || month > 12)
    {
        return false;
    }

    Wire.beginTransmission(DS3231_ADDRESS);
    Wire.write(0x00);
    Wire.write(decimalToBcd(dateTime.tm_sec));
    Wire.write(decimalToBcd(dateTime.tm_min));
    Wire.write(decimalToBcd(dateTime.tm_hour)); // 24-hour mode
    Wire.write(decimalToBcd(dateTime.tm_wday + 1)); // Sunday = 1
    Wire.write(decimalToBcd(dateTime.tm_mday));

    uint8_t encodedMonth = decimalToBcd(month);
    if (year >= 2100)
    {
        encodedMonth |= 0x80U;
    }
    Wire.write(encodedMonth);
    Wire.write(decimalToBcd(year % 100));

    if (Wire.endTransmission() != 0)
    {
        return false;
    }

    // Clear the oscillator-stop flag after setting the RTC.
    uint8_t status = 0;
    if (!i2cReadRegisters(DS3231_ADDRESS, 0x0F, &status, 1))
    {
        return false;
    }
    return i2cWriteRegister(DS3231_ADDRESS, 0x0F, status & ~0x80U);
}

// Wi-Fi connection and clock
enum class WifiTimeSync { idle, connecting, waitingForNtp, complete };
WifiTimeSync wifiTimeSync = WifiTimeSync::idle;
unsigned long wifiTimeSyncStarted = 0;

void initializeWifi()
{
    if (WIFI_SSID[0] == '\0')
    {
        return;
    }

    log_printf("Connecting to Wi-Fi for NTP time sync.\n");
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    wifiTimeSync = WifiTimeSync::connecting;
    wifiTimeSyncStarted = millis();
}

void stopWifiTimeSync(bool synced)
{
    if (wifiTimeSync == WifiTimeSync::waitingForNtp)
    {
        esp_sntp_stop();
    }
    WiFi.mode(WIFI_OFF);
    wifiTimeSync = synced ? WifiTimeSync::complete : WifiTimeSync::idle;
    wifiTimeSyncStarted = millis();
}

void serviceWifiTimeSync()
{
    const unsigned long elapsed = millis() - wifiTimeSyncStarted;
    switch (wifiTimeSync)
    {
    case WifiTimeSync::idle:
        if (WIFI_SSID[0] != '\0' && elapsed >= WIFI_TIME_RETRY_INTERVAL)
        {
            initializeWifi();
        }
        break;
    case WifiTimeSync::connecting:
        if (WiFi.status() == WL_CONNECTED)
        {
            sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
            configTime(8 * 60 * 60, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
            wifiTimeSync = WifiTimeSync::waitingForNtp;
            wifiTimeSyncStarted = millis();
        }
        else if (elapsed >= WIFI_CONNECT_TIMEOUT)
        {
            log_printf("Wi-Fi time sync could not connect. Retrying in 60 seconds.\n");
            stopWifiTimeSync(false);
        }
        break;
    case WifiTimeSync::waitingForNtp:
        if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED)
        {
            tm malaysiaTime = {};
            if (getLocalTime(&malaysiaTime, 0))
            {
                if (i2cDevicePresent(DS3231_ADDRESS))
                {
                    if (setDs3231DateTime(malaysiaTime))
                    {
                        log_printf("DS3231 set from NTP (Malaysia time).\n");
                    }
                    else
                    {
                        log_printf("NTP succeeded. DS3231 write failed.\n");
                    }
                }
                log_printf("NTP time synchronized. Wi-Fi off.\n");
                stopWifiTimeSync(true);
                break;
            }
        }
        if (elapsed >= NTP_SYNC_TIMEOUT || WiFi.status() != WL_CONNECTED)
        {
            log_printf("NTP time sync timed out. Retrying in 60 seconds.\n");
            stopWifiTimeSync(false);
        }
        break;
    case WifiTimeSync::complete:
        break;
    }
}

bool validBcd(uint8_t value)
{
    return (value & 0x0FU) <= 9U && ((value >> 4U) & 0x0FU) <= 9U;
}

Ds3231Reading readDs3231()
{
    Ds3231Reading reading;
    reading.detected = i2cDevicePresent(DS3231_ADDRESS);
    uint8_t timeData[7];
    uint8_t status = 0;
    uint8_t temperatureData[2];
    if (
        !reading.detected ||
        !i2cReadRegisters(DS3231_ADDRESS, 0x00, timeData, sizeof(timeData)) ||
        !i2cReadRegisters(DS3231_ADDRESS, 0x0F, &status, 1) ||
        !i2cReadRegisters(DS3231_ADDRESS, 0x11, temperatureData, sizeof(temperatureData))
    )
    {
        return reading;
    }

    const uint8_t rawSecond = timeData[0] & 0x7FU;
    const uint8_t rawMinute = timeData[1] & 0x7FU;
    const uint8_t rawHour = timeData[2];
    const uint8_t rawDay = timeData[4] & 0x3FU;
    const uint8_t rawMonth = timeData[5] & 0x1FU;
    const uint8_t rawYear = timeData[6];
    if (
        !validBcd(rawSecond) || !validBcd(rawMinute) ||
        !validBcd(rawDay) || !validBcd(rawMonth) || !validBcd(rawYear)
    )
    {
        return reading;
    }

    reading.second = bcdToDecimal(rawSecond);
    reading.minute = bcdToDecimal(rawMinute);
    if ((rawHour & 0x40U) != 0U)
    {
        const uint8_t hour12 = bcdToDecimal(rawHour & 0x1FU);
        const bool isPm = (rawHour & 0x20U) != 0U;
        reading.hour = (hour12 % 12U) + (isPm ? 12U : 0U);
    }
    else
    {
        if (!validBcd(rawHour & 0x3FU))
        {
            return reading;
        }
        reading.hour = bcdToDecimal(rawHour & 0x3FU);
    }
    reading.day = bcdToDecimal(rawDay);
    reading.month = bcdToDecimal(rawMonth);
    reading.year = 2000U + bcdToDecimal(rawYear);
    if ((timeData[5] & 0x80U) != 0U)
    {
        reading.year += 100U;
    }
    if (
        reading.second > 59U || reading.minute > 59U || reading.hour > 23U ||
        reading.day < 1U || reading.day > 31U ||
        reading.month < 1U || reading.month > 12U
    )
    {
        return reading;
    }

    reading.temperatureC =
        static_cast<int8_t>(temperatureData[0]) +
        static_cast<float>(temperatureData[1] >> 6U) * 0.25F;
    reading.oscillatorStopped = (status & 0x80U) != 0U;
    reading.timeValid = !reading.oscillatorStopped;
    reading.valid = true;
    return reading;
}

// RS485 Modbus RTU solar-radiation sensor
uint16_t calculateModbusCrc(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x0001U) != 0U
                ? static_cast<uint16_t>((crc >> 1U) ^ 0xA001U)
                : static_cast<uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

void setRs485TransmitMode(bool transmit)
{
    digitalWrite(
        RS485_RTS_PIN,
        transmit ? RS485_RTS_TRANSMIT_LEVEL : !RS485_RTS_TRANSMIT_LEVEL
    );
}

void initializeRs485()
{
    pinMode(RS485_RTS_PIN, OUTPUT);
    setRs485TransmitMode(false);
    RS485.begin(
        SOLAR_MODBUS_BAUD,
        SERIAL_8N1,
        RS485_RX_PIN,
        RS485_TX_PIN
    );
}

SolarRadiationReading readSolarRadiation()
{
    SolarRadiationReading reading;
    while (RS485.available())
    {
        RS485.read();
    }

    uint8_t request[8] = {
        SOLAR_MODBUS_ADDRESS,
        0x03, // read holding register
        static_cast<uint8_t>(SOLAR_RADIATION_REGISTER >> 8U),
        static_cast<uint8_t>(SOLAR_RADIATION_REGISTER & 0xFFU),
        0x00,
        0x01,
        0x00,
        0x00
    };
    const uint16_t requestCrc = calculateModbusCrc(request, 6);
    request[6] = static_cast<uint8_t>(requestCrc & 0xFFU);
    request[7] = static_cast<uint8_t>(requestCrc >> 8U);

    setRs485TransmitMode(true);
    delayMicroseconds(250);
    RS485.write(request, sizeof(request));
    RS485.flush();
    delayMicroseconds(500);
    setRs485TransmitMode(false);

    uint8_t response[16] = {};
    size_t responseLength = 0;
    const unsigned long responseStarted = millis();
    while (millis() - responseStarted < RS485_RESPONSE_TIMEOUT)
    {
        while (RS485.available() && responseLength < sizeof(response))
        {
            response[responseLength++] = static_cast<uint8_t>(RS485.read());
        }

        if (
            responseLength >= 5 &&
            (response[1] & 0x80U) != 0U
        )
        {
            break;
        }

        if (
            responseLength >= 3 &&
            responseLength >= static_cast<size_t>(response[2]) + 5U
        )
        {
            break;
        }
        delay(1);
    }

    if (responseLength == 0)
    {
        return reading;
    }
    if (responseLength < 5)
    {
        log_printf("RS485 solar sensor: short response (%u bytes)\n",
                      static_cast<unsigned int>(responseLength));
        return reading;
    }

    const uint16_t receivedCrc =
        static_cast<uint16_t>(response[responseLength - 2]) |
        (static_cast<uint16_t>(response[responseLength - 1]) << 8U);
    const uint16_t calculatedCrc =
        calculateModbusCrc(response, responseLength - 2);
    if (receivedCrc != calculatedCrc)
    {
        log_printf("RS485 solar sensor: CRC error\n");
        return reading;
    }
    if (response[0] != SOLAR_MODBUS_ADDRESS)
    {
        log_printf("RS485 solar sensor: unexpected slave 0x%02X\n", response[0]);
        return reading;
    }
    reading.detected = true;
    if ((response[1] & 0x80U) != 0U)
    {
        log_printf("RS485 solar sensor: Modbus exception 0x%02X\n", response[2]);
        return reading;
    }
    if (responseLength != 7 || response[1] != 0x03 || response[2] != 0x02)
    {
        log_printf("RS485 solar sensor: unexpected response format\n");
        return reading;
    }

    reading.rawValue =
        (static_cast<uint16_t>(response[3]) << 8U) | response[4];
    reading.irradianceWm2 =
        static_cast<float>(reading.rawValue) * SOLAR_RADIATION_WM2_PER_COUNT;
    reading.valid = true;
    return reading;
}

// SN-3000-FSJT-NPN pulse-output wind sensor
void IRAM_ATTR handleWindPulse()
{
    const uint32_t now = micros();
    portENTER_CRITICAL_ISR(&windPulseMux);
    if (now - windLastPulseMicros >= WIND_MIN_PULSE_INTERVAL_US)
    {
        ++windPulseCount;
        windLastPulseMicros = now;
    }
    portEXIT_CRITICAL_ISR(&windPulseMux);
}

void initializeWindSensor()
{
    pinMode(WIND_SPEED_PIN, INPUT_PULLUP);
    portENTER_CRITICAL(&windPulseMux);
    windPulseCount = 0;
    windLastPulseMicros = 0;
    portEXIT_CRITICAL(&windPulseMux);
    previousWindPulseCount = 0;
    previousWindSampleMillis = millis();
    attachInterrupt(
        digitalPinToInterrupt(WIND_SPEED_PIN),
        handleWindPulse,
        FALLING
    );
}

WindSpeedReading readWindSpeed()
{
    WindSpeedReading reading;
    uint32_t currentPulseCount = 0;
    portENTER_CRITICAL(&windPulseMux);
    currentPulseCount = windPulseCount;
    portEXIT_CRITICAL(&windPulseMux);

    const unsigned long now = millis();
    const unsigned long elapsedMillis = now - previousWindSampleMillis;
    reading.pulseCount = currentPulseCount - previousWindPulseCount;
    previousWindPulseCount = currentPulseCount;
    previousWindSampleMillis = now;

    if (elapsedMillis < WIND_MIN_SAMPLE_INTERVAL_MS)
    {
        return reading;
    }

    reading.sampleDurationSeconds = elapsedMillis / 1000.0F;
    const float pulseFrequencyHz =
        static_cast<float>(reading.pulseCount) * 1000.0F /
        static_cast<float>(elapsedMillis);
    reading.speedMs = pulseFrequencyHz * WIND_SPEED_MS_PER_HZ;
    reading.valid = true;
    return reading;
}

SensorReadings readAllSensors()
{
    SensorReadings readings;
    readings.sht45 = readSht45();
    readings.mcp9808 = readMcp9808();
    readings.mlx90614 = readMlx90614();
    readings.bme280 = readBme280();
    readings.mpu6050 = readMpu6050();
    readings.ds3231 = readDs3231();
    readings.solarRadiation = readSolarRadiation();
    if (WIND_SENSOR_ENABLED)
    {
        readings.windSpeed = readWindSpeed();
    }
    return readings;
}

// Empty CSV fields represent unavailable sensor values.
void appendCsvValue(String &row, float value, bool valid, unsigned int decimals = 3)
{
    row += ',';
    if (valid)
    {
        row += String(value, decimals);
    }
}

bool appendSensorReadingsToSd(const SensorReadings &r)
{
    if (!sdInitialized && !initializeSdCard())
    {
        return false;
    }
    File file = SD.open(SD_LOG_PATH, FILE_APPEND);
    if (!file)
    {
        log_printf("SD log: could not open sensor_readings.csv.\n");
        SD.end();
        sdInitialized = false;
        return false;
    }

    String row;
    row.reserve(640);
    if (file.size() == 0)
    {
        row += "timestamp,uptime_ms,sht45_temperature_c,sht45_humidity_percent,"
               "mcp9808_temperature_c,mlx90614_ambient_c,mlx90614_object_c,"
               "bme280_temperature_c,bme280_humidity_percent,bme280_pressure_hpa,"
               "mpu6050_accel_x_g,mpu6050_accel_y_g,mpu6050_accel_z_g,"
               "mpu6050_gyro_x_dps,mpu6050_gyro_y_dps,mpu6050_gyro_z_dps,"
               "mpu6050_temperature_c,ds3231_temperature_c,solar_irradiance_wm2,"
               "solar_raw,wind_speed_ms,wind_pulses,wind_sample_seconds\n";
    }
    if (r.ds3231.valid && r.ds3231.timeValid)
    {
        char timestamp[24];
        snprintf(timestamp, sizeof(timestamp), "%04u-%02u-%02u %02u:%02u:%02u",
                 r.ds3231.year, r.ds3231.month, r.ds3231.day,
                 r.ds3231.hour, r.ds3231.minute, r.ds3231.second);
        row += timestamp;
    }
    else if (wifiTimeSync == WifiTimeSync::complete)
    {
        tm malaysiaTime = {};
        char timestamp[24];
        if (getLocalTime(&malaysiaTime, 0) &&
            strftime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S", &malaysiaTime) > 0)
        {
            row += timestamp;
        }
    }
    row += ',';
    row += String(millis());
    appendCsvValue(row, r.sht45.temperatureC, r.sht45.valid);
    appendCsvValue(row, r.sht45.humidityPercent, r.sht45.valid);
    appendCsvValue(row, r.mcp9808.temperatureC, r.mcp9808.valid);
    appendCsvValue(row, r.mlx90614.ambientTemperatureC, r.mlx90614.valid);
    appendCsvValue(row, r.mlx90614.objectTemperatureC, r.mlx90614.valid);
    appendCsvValue(row, r.bme280.temperatureC, r.bme280.valid);
    appendCsvValue(row, r.bme280.humidityPercent, r.bme280.valid);
    appendCsvValue(row, r.bme280.pressureHpa, r.bme280.valid);
    appendCsvValue(row, r.mpu6050.accelerationXG, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.accelerationYG, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.accelerationZG, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.gyroXDps, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.gyroYDps, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.gyroZDps, r.mpu6050.valid);
    appendCsvValue(row, r.mpu6050.temperatureC, r.mpu6050.valid);
    appendCsvValue(row, r.ds3231.temperatureC, r.ds3231.valid);
    appendCsvValue(row, r.solarRadiation.irradianceWm2, r.solarRadiation.valid);
    appendCsvValue(row, r.solarRadiation.rawValue, r.solarRadiation.valid, 0);
    appendCsvValue(row, r.windSpeed.speedMs, r.windSpeed.valid);
    row += ',';
    if (r.windSpeed.valid)
    {
        row += String(r.windSpeed.pulseCount);
    }
    appendCsvValue(row, r.windSpeed.sampleDurationSeconds, r.windSpeed.valid);
    row += '\n';

    const size_t written = file.print(row);
    file.flush();
    file.close();
    if (written != row.length())
    {
        log_printf("SD log: incomplete write; check card capacity.\n");
        SD.end();
        sdInitialized = false;
        return false;
    }
    log_printf("SD log: appended readings to /sensor_readings.csv.\n");
    return true;
}

void appendLoRaWanDiagnosticsToSd()
{
    constexpr size_t BATCH_SIZE = 16;
    LoRaWanDiagnostic record;
    if (!takeLoRaWanDiagnostic(record)) { return; }
    // The sampling loop owns both SD files. The radio task only enqueues records.
    File file = SD.open("/lorawan.log", FILE_APPEND);
    if (!file)
    {
        log_printf("SD log: could not open lorawan.log.\n");
        return;
    }
    for (size_t count = 1; count <= BATCH_SIZE; ++count)
    {
        if (file.println(record.line) != std::strlen(record.line) + 2)
        {
            log_printf("SD log: incomplete write to lorawan.log.\n");
            break;
        }
        if (count == BATCH_SIZE || !takeLoRaWanDiagnostic(record)) { break; }
    }
    file.close();
}

void printSensorReadings(const SensorReadings &readings)
{
    log_printf("\nSensor readings at %lu s\n", millis() / 1000UL);
    if (
        !readings.sht45.detected && !readings.mcp9808.detected &&
        !readings.mlx90614.detected && !readings.bme280.detected &&
        !readings.mpu6050.detected && !readings.ds3231.detected &&
        !readings.solarRadiation.detected && !readings.windSpeed.valid
    )
    {
        log_printf("  No sensors detected.\n");
        return;
    }

    if (readings.sht45.valid)
    {
        log_printf("  SHT45     : %.2f C, %.2f %%RH\n",
                      readings.sht45.temperatureC,
                      readings.sht45.humidityPercent);
    }
    else if (readings.sht45.detected)
    {
        log_printf("  SHT45     : reading unavailable\n");
    }
    if (readings.mcp9808.valid)
    {
        log_printf("  CJMCU-9808: %.2f C\n", readings.mcp9808.temperatureC);
    }
    else if (readings.mcp9808.detected)
    {
        log_printf("  CJMCU-9808: reading unavailable\n");
    }
    if (readings.mlx90614.valid)
    {
        log_printf("  GY-906    : ambient %.2f C, object %.2f C\n",
                      readings.mlx90614.ambientTemperatureC,
                      readings.mlx90614.objectTemperatureC);
    }
    else if (readings.mlx90614.detected)
    {
        log_printf("  GY-906    : reading unavailable\n");
    }
    if (readings.bme280.valid)
    {
        log_printf("  BME280    : %.2f C, %.2f %%RH, %.1f hPa (0x%02X)\n",
                      readings.bme280.temperatureC,
                      readings.bme280.humidityPercent,
                      readings.bme280.pressureHpa,
                      bmeAddress);
    }
    else if (readings.bme280.detected)
    {
        log_printf("  BME280    : reading unavailable (0x%02X)\n", bmeAddress);
    }
    if (readings.mpu6050.valid)
    {
        log_printf("  MPU-6050  : accel [%.3f, %.3f, %.3f] g\n",
                      readings.mpu6050.accelerationXG,
                      readings.mpu6050.accelerationYG,
                      readings.mpu6050.accelerationZG);
        log_printf("               gyro [%.2f, %.2f, %.2f] dps, %.2f C\n",
                      readings.mpu6050.gyroXDps,
                      readings.mpu6050.gyroYDps,
                      readings.mpu6050.gyroZDps,
                      readings.mpu6050.temperatureC);
    }
    else if (readings.mpu6050.detected)
    {
        log_printf("  MPU-6050  : reading unavailable\n");
    }
    if (readings.ds3231.valid)
    {
        log_printf("  DS3231    : %04u-%02u-%02u %02u:%02u:%02u, %.2f C%s\n",
                      readings.ds3231.year,
                      readings.ds3231.month,
                      readings.ds3231.day,
                      readings.ds3231.hour,
                      readings.ds3231.minute,
                      readings.ds3231.second,
                      readings.ds3231.temperatureC,
                      readings.ds3231.timeValid ? "" : " (time not set/invalid)");
    }
    else if (readings.ds3231.detected)
    {
        log_printf("  DS3231    : reading unavailable\n");
    }
    if (readings.solarRadiation.valid)
    {
        log_printf("  Solar RS485: %.1f W/m^2 (raw %u)\n",
                      readings.solarRadiation.irradianceWm2,
                      readings.solarRadiation.rawValue);
    }
    else if (readings.solarRadiation.detected)
    {
        log_printf("  Solar RS485: reading unavailable\n");
    }
    if (readings.windSpeed.valid)
    {
        log_printf("  Wind GPIO7 : %.2f m/s (%lu pulses over %.1f s)\n",
                      readings.windSpeed.speedMs,
                      static_cast<unsigned long>(readings.windSpeed.pulseCount),
                      readings.windSpeed.sampleDurationSeconds);
    }
}

bool serviceSensorSampling(SensorReadings &readings)
{
    constexpr unsigned long SERIAL_REPORT_INTERVAL = 30000UL;
    const unsigned long now = millis();
    const unsigned long serialElapsed = now - lastSerialReport;
    const unsigned long sdElapsed = now - lastSdLog;
    const bool reportDue = serialElapsed >= SERIAL_REPORT_INTERVAL;
    const bool sdDue = sdLoggingStarted && sdElapsed >= SD_LOG_INTERVAL;
    if (
        (!reportDue && !sdDue) ||
        (WIND_SENSOR_ENABLED && now - previousWindSampleMillis < WIND_MIN_SAMPLE_INTERVAL_MS)
    )
    {
        return false;
    }

    readings = readAllSensors();
    // Advance by whole intervals to preserve cadence without backfilling samples.
    if (reportDue)
    {
        lastSerialReport += (serialElapsed / SERIAL_REPORT_INTERVAL) * SERIAL_REPORT_INTERVAL;
        printSensorReadings(readings);
    }
    if (sdDue)
    {
        lastSdLog += (sdElapsed / SD_LOG_INTERVAL) * SD_LOG_INTERVAL;
        if (appendSensorReadingsToSd(readings)) { appendLoRaWanDiagnosticsToSd(); }
    }
    return true;
}

// LoRaWAN payload
bool finiteMeasurements(std::initializer_list<float> values)
{
    for (const float value : values)
    {
        if (!std::isfinite(value))
        {
            return false;
        }
    }
    return true;
}

void writePayloadField(LoRaWanPayload &payload, size_t offset, uint16_t value)
{
    payload[offset] = static_cast<uint8_t>(value >> 8U);
    payload[offset + 1] = static_cast<uint8_t>(value);
}

float boundedPayloadValue(size_t offset, float value, float scale, float minimum, float maximum)
{
    const float rounded = std::round(value * scale);
    const float bounded = std::fmin(std::fmax(rounded, minimum), maximum);
    if (rounded != bounded)
    {
        log_printf("SENSOR uptime_ms=%lu event=payload_field_saturated offset=%u\n",
                   millis(), static_cast<unsigned>(offset));
    }
    return bounded;
}

void writeSignedPayloadField(LoRaWanPayload &payload, size_t offset, float value, float scale)
{
    const float bounded = boundedPayloadValue(offset, value, scale, INT16_MIN, INT16_MAX);
    writePayloadField(payload, offset, static_cast<int16_t>(bounded));
}

void writeUnsignedPayloadField(LoRaWanPayload &payload, size_t offset, float value, float scale)
{
    const float bounded = boundedPayloadValue(offset, value, scale, 0, UINT16_MAX);
    writePayloadField(payload, offset, static_cast<uint16_t>(bounded));
}

LoRaWanPayload buildSensorPayload(const SensorReadings &readings)
{
    // Version 5, FPort 10. Each unavailable sensor keeps its bit and bytes clear.
    LoRaWanPayload payload{};
    payload[0] = 5;

    const auto &sht = readings.sht45;
    if (sht.valid && finiteMeasurements({sht.temperatureC, sht.humidityPercent}))
    {
        payload[1] |= 0x01;
        writeSignedPayloadField(payload, 2, sht.temperatureC, 100.0F);
        writeUnsignedPayloadField(payload, 4, sht.humidityPercent, 100.0F);
    }
    const auto &mlx = readings.mlx90614;
    if (mlx.valid && finiteMeasurements({mlx.ambientTemperatureC, mlx.objectTemperatureC}))
    {
        payload[1] |= 0x02;
        writeSignedPayloadField(payload, 6, mlx.ambientTemperatureC, 100.0F);
        writeSignedPayloadField(payload, 8, mlx.objectTemperatureC, 100.0F);
    }
    const auto &bme = readings.bme280;
    if (bme.valid && finiteMeasurements({bme.temperatureC, bme.humidityPercent, bme.pressureHpa}))
    {
        payload[1] |= 0x04;
        writeSignedPayloadField(payload, 10, bme.temperatureC, 100.0F);
        writeUnsignedPayloadField(payload, 12, bme.humidityPercent, 100.0F);
        writeUnsignedPayloadField(payload, 14, bme.pressureHpa, 10.0F);
    }
    const auto &mpu = readings.mpu6050;
    if (mpu.valid && finiteMeasurements({
            mpu.accelerationXG, mpu.accelerationYG, mpu.accelerationZG,
            mpu.gyroXDps, mpu.gyroYDps, mpu.gyroZDps, mpu.temperatureC
        }))
    {
        payload[1] |= 0x08;
        writeSignedPayloadField(payload, 16, mpu.accelerationXG, 1000.0F);
        writeSignedPayloadField(payload, 18, mpu.accelerationYG, 1000.0F);
        writeSignedPayloadField(payload, 20, mpu.accelerationZG, 1000.0F);
        writeSignedPayloadField(payload, 22, mpu.gyroXDps, 100.0F);
        writeSignedPayloadField(payload, 24, mpu.gyroYDps, 100.0F);
        writeSignedPayloadField(payload, 26, mpu.gyroZDps, 100.0F);
        writeSignedPayloadField(payload, 28, mpu.temperatureC, 100.0F);
    }
    const auto &solar = readings.solarRadiation;
    if (solar.valid && std::isfinite(solar.irradianceWm2))
    {
        payload[1] |= 0x10;
        writeUnsignedPayloadField(payload, 30, solar.irradianceWm2, 10.0F);
    }
    const auto &wind = readings.windSpeed;
    if (wind.valid && std::isfinite(wind.speedMs))
    {
        payload[1] |= 0x20;
        writeUnsignedPayloadField(payload, 32, wind.speedMs, 100.0F);
    }
    const auto &mcp = readings.mcp9808;
    if (mcp.valid && std::isfinite(mcp.temperatureC))
    {
        payload[1] |= 0x40;
        writeSignedPayloadField(payload, 34, mcp.temperatureC, 100.0F);
    }
    return payload;
}

void setup()
{
    delay(3000);
    // Use the ESP32 console that also emits the Arduino driver errors.
    log_printf("\n#############################################\n");
    log_printf("# ESP32-S3 + RAK3172 LoRaWAN sensor telemetry\n");
    log_printf("#############################################\n");
    log_printf("RAK3172 UART: GPIO17 TX, GPIO18 RX\n");
    log_printf("I2C: GPIO9 SDA, GPIO8 SCL\n");
    log_printf("SD SPI: GPIO10 CS, GPIO11 SCK, GPIO12 MOSI, GPIO13 MISO\n");
    log_printf("CJMCU-9808: VDD -> 3.3 V, A0/A1/A2 -> GND (0x18), shared I2C\n");
    log_printf("RS485: GPIO5 TX -> RX-I, GPIO4 RX <- TX-O, GPIO6 -> RTS\n");
    log_printf("Wind: GPIO7 <- blue NPN output, with 4.7k-5.1k pull-up to 3.3 V\n");
    log_printf("IMPORTANT: MPU-6050 AD0 must connect to 3.3 V (address 0x69)\n");
    log_printf("           because DS3231 uses the fixed address 0x68.\n");

    initializeSdCard();
    if (WIND_SENSOR_ENABLED)
    {
        initializeWindSensor();
    }
    i2cBusInitialized = Wire.begin(SDA_PIN, SCL_PIN, 100000); // GY-906/MLX90614 SMBus-compatible speed
    initializeRs485();
    initializeLoRaWan();
    initializeWifi();
    const SensorReadings initialReadings = readAllSensors();
    printSensorReadings(initialReadings);
    appendSensorReadingsToSd(initialReadings);
    queueLoRaWanPayload(buildSensorPayload(initialReadings));
    lastSerialReport = lastSdLog = millis();
    sdLoggingStarted = true;
}

void loop()
{
    serviceWifiTimeSync();

    SensorReadings scheduledReadings;
    if (serviceSensorSampling(scheduledReadings))
    {
        queueLoRaWanPayload(buildSensorPayload(scheduledReadings));
    }
    delay(10);
}
