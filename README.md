# Capstone sensor firmware

PlatformIO target: `esp32-s3-devkitc-1` (Arduino). Serial monitor: 115200 baud.

Use the board's native USB JTAG/serial port (shown as `/dev/cu.usbmodem...` on
macOS). Firmware status and sensor reports use the same ESP32 console as the
driver errors. After flashing, reopen the monitor and press RESET to capture
startup.

## CJMCU-9808 temperature sensor wiring

The CJMCU-9808 is an MCP9808 I2C temperature breakout. Connect it with power off,
using the printed pin labels (header order varies by breakout):

| CJMCU-9808 pin | ESP32-S3 connection |
|---|---|
| VDD / VCC / VIN | 3V3 (3.3 V) |
| GND | GND |
| SDA | GPIO9 |
| SCL | GPIO8 |
| A0, A1, A2 (if exposed) | GND, selecting address `0x18` |
| ALERT / AL / INT | Leave unconnected |

SDA and SCL share the existing sensor bus; no extra GPIOs are needed. Power this
breakout from 3.3 V so its I2C pull-ups use the ESP32's logic voltage. If address
pads are already strapped low, keep them that way; do not bridge a pad strapped
to VDD to ground. If your board has no address pins, retain its default address.

The firmware checks the manufacturer/device IDs at `0x18`, enables continuous
conversion with 0.0625 C resolution, and prints `CJMCU-9808: ... C` at startup
and every 30 seconds. Missing/read-failed sensors are marked invalid and
retried at the next sample. Resolution is the measurement step, not accuracy.

See the [Microchip MCP9808 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP9808-0.5C-Maximum-Accuracy-Digital-Temperature-Sensor-Data-Sheet-DS20005095B.pdf)
for electrical requirements, addressing, and temperature register format.

## LoRaWAN uplink

The ESP32-S3 sends the latest sensor sample to The Things Network (TTN) through
the RAK3172. It uses OTAA, Class A and ADR on AS923-1 and retains an existing
local session when available. Explicit session loss triggers OTAA with a
jittered exponential delay. An unconfirmed uplink is scheduled when the modem
is ready and then every 120 seconds by default.

| ESP32-S3 | RAK3172 |
|---|---|
| GPIO17 (TX) | UART2 RX |
| GPIO18 (RX) | UART2 TX |
| GND | GND |

The modem uses 115200 baud, 8N1. Use the TTN device's DevEUI, JoinEUI and AppKey in
the ignored `include/secrets.h` file. If the file is absent, start with
`include/secrets.example.h`. Use the existing [TTN uplink formatter](ttn-uplink-decoder.js)
for the 36-byte version-5 payload on FPort 10. The formatter marks unavailable
sensor groups and TTN supplies the receive timestamp.
[RAK3172 modem setup](https://docs.rakwireless.com/product-categories/wisduo/rak3172-module/lorawan-modem-at-commands/)

The firmware schedules a one-shot LinkCheck every 120 locally completed
uplinks by default. A missed response is diagnostic evidence. Forced recovery
for a suspected stale session is disabled by default. With 400 ms uplink dwell
time, AS923 DR2 can carry up to 11 application bytes before MAC options. The
firmware records a rejection and resumes with the next sample.

Serial records and `/lorawan.log` distinguish accepted commands, local TX
completion and received network responses. Use TTN Live Data to measure
application delivery. The [field guide](docs/lorawan-field-validation.md)
documents the settings, airtime limits, gateway checks and deployment procedure.

## Wi-Fi time sync

Set `CAPSTONE_WIFI_SSID` and leave `CAPSTONE_WIFI_PASSWORD` empty for an open
network. An empty SSID disables NTP. The ESP32 starts time sync in the background
and turns Wi-Fi off when it succeeds or times out. Failed attempts retry after
60 seconds. Successful NTP sync sets the system clock and updates the DS3231
when available. The firmware uses Malaysia time (UTC+8) for local timestamps.

## Serial monitor and SD logging

The serial monitor at 115200 baud lists responding sensors and their readings
at startup and every 30 seconds. The SPI SD logger records readings to
`/sensor_readings.csv` every 60 seconds. Sampling, SD logging, and LoRaWAN
uplinks run independently of Wi-Fi and NTP.

Unavailable readings appear as empty CSV fields. Set `WIND_SENSOR_ENABLED` to
`false` in `src/main.cpp` when the wind sensor is absent. An unplugged pulse
input and calm conditions both produce zero pulses.

Build and upload with PlatformIO, then open the serial monitor at 115200 baud.

### Host checks

```sh
python3 test/test-firmware.py
python3 test/test-rak-recovery.py
node test/test-ttn-uplink-decoder.js
```

The firmware and RAK3172 host tests use `clang++` (or `CXX`) with address and
undefined-behavior sanitizers. A board and gateway are needed to verify a live
TTN join and uplink.
