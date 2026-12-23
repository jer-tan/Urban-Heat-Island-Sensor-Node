# Capstone Urban Heat Island Sensor Node

A LiFePO₄-powered environmental monitoring node for outdoor urban heat island
research in Malaysia. The ESP32-S3 records measurements on microSD and sends
the latest sample to The Things Network (TTN) through a RAK3172 LoRaWAN modem.
The local record continues through radio and Wi-Fi outages, so researchers can
compare measurements collected on site with uplinks received by TTN.

```mermaid
flowchart LR
    sensors["Environmental sensors"] --> esp["ESP32-S3"]
    esp --> sd["microSD logs"]
    esp -->|UART| modem["RAK3172"]
    modem -->|AS923-1 LoRaWAN| gateway["RAK7289V2 gateway"]
    gateway --> ttn["The Things Network"]
    ttn -.-> loranoc["LoraNOC integration"]
```

The deployment gateway runs ChirpStack Gateway OS. The node firmware is Arduino
C++ built with PlatformIO. A dedicated FreeRTOS task takes the latest available
sample from a one-item queue for each uplink.

| Output | Default cadence | What it contains |
| --- | --- | --- |
| USB serial | At startup and every 30 seconds | Sensor readings and firmware status |
| `/sensor_readings.csv` on microSD | At startup and every 60 seconds | Measurements, a local timestamp when available, and ESP32 uptime |
| `/lorawan.log` on microSD | Written with scheduled CSV logging | Modem state, uplink attempts, LinkCheck results, and recovery events |
| TTN uplink | When ready, then every 120 seconds | Latest sample as a 36-byte version-5 payload on FPort 10 |

## Hardware and wiring

| Sensor | Measurements | Interface |
| --- | --- | --- |
| SHT45 | Air temperature and relative humidity | I²C `0x44` |
| CJMCU-9808 (MCP9808) | Temperature | I²C `0x18` |
| GY-906 (MLX90614) | Infrared object temperature and sensor ambient temperature | I²C `0x5A` |
| BME280 | Temperature, relative humidity, and pressure | I²C `0x76` or `0x77` |
| MPU-6050 | Acceleration, angular velocity, and sensor temperature | I²C `0x69` |
| DS3231 | Real-time clock and chip temperature | I²C `0x68` |
| Solar irradiance sensor | Irradiance | RS-485 Modbus RTU |
| Anemometer | Wind speed from pulses | GPIO7 |

| Connection | ESP32-S3 pins |
| --- | --- |
| Shared I²C | SDA GPIO9, SCL GPIO8 |
| RAK3172 modem | GPIO17 TX → modem UART2 RX, GPIO18 RX ← modem UART2 TX, common ground. ESP32 UART1 at 115200 baud, 8N1 |
| RS-485 transceiver | GPIO5 TX → RX-I, GPIO4 RX ← TX-O, GPIO6 → RTS/direction control |
| microSD over SPI | GPIO10 CS, GPIO11 SCK, GPIO12 MOSI, GPIO13 MISO |
| Wind pulse input | GPIO7 with a 4.7–5.1 kΩ pull-up to 3.3 V |

- Tie MPU-6050 AD0 high to select `0x69`. The DS3231 uses `0x68` on the same bus.
- Connect the CJMCU-9808 breakout to 3.3 V and ground. Its SDA and SCL join the
  shared bus. If its A0–A2 address pins are exposed, use the `0x18` strap
  configuration and leave ALERT unconnected. Follow the breakout's pin labels
  and existing address straps. [MCP9808 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP9808-0.5C-Maximum-Accuracy-Digital-Temperature-Sensor-Data-Sheet-DS20005095B.pdf)
- The solar sensor defaults are 4800 baud, Modbus address 1, and holding
  register `0x0000`. Match the constants to the installed transmitter. Set
  `WIND_SENSOR_ENABLED` to `false` on a node without the wind sensor.
  [Sensor configuration](src/main.cpp)

## Build and run

### 1. Configure the node

Install PlatformIO Core or the PlatformIO IDE and open the project folder. If
`include/secrets.h` is missing, create it from the example.

```sh
cp include/secrets.example.h include/secrets.h
```

Register the node with OTAA in TTN. Select an AS923-1 plan that matches the
gateway's configured channels, and match the device's MAC and PHY versions
to its RUI3 firmware. Enter the device credentials in the gitignored
`include/secrets.h`.

| Setting | Value |
| --- | --- |
| `CAPSTONE_LORAWAN_DEV_EUI` | DevEUI as 16 hexadecimal digits |
| `CAPSTONE_LORAWAN_JOIN_EUI` | JoinEUI as 16 hexadecimal digits |
| `CAPSTONE_LORAWAN_APP_KEY` | AppKey as 32 hexadecimal digits |
| `CAPSTONE_WIFI_SSID`, `CAPSTONE_WIFI_PASSWORD` | Optional Wi-Fi credentials for NTP. Leave the password empty for an open network, or the SSID empty to disable NTP |

For a local sensor and SD test, leave the OTAA fields empty. With OTAA
configured, the modem uses Class A, adaptive data rate (ADR), and unconfirmed uplinks.
Install the JavaScript uplink formatter under **Payload formatters → Uplink**
in TTN to get named sensor fields and validity flags. [TTN formatter](ttn-uplink-decoder.js)

### 2. Build, upload, and open the console

Connect the board through its native USB serial port, shown as
`/dev/cu.usbmodem…` on macOS. Close the serial monitor before uploading.

```sh
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
pio device monitor -b 115200
```

If the monitor opens after startup, press RESET to capture the boot output.

### 3. Verify the first sample

1. Look for `event=modem` with the RUI3 version and
   `event=local_status value=joined` in the console.
2. Check that the node adds a row to `/sensor_readings.csv`.
3. In TTN **Live data**, look for an application uplink with `f_port=10` and
   `payload_version=5` when the supplied formatter is active.
   `event=local_tx_done` records a modem completion on the node.

A hardware test delivered the full v5 payload to TTN at AS923-1 DR3
(SF9/BW125). If the modem rejects a sample at DR2 and stays there, the firmware
attempts DR3 once in the observed session at a subsequent scheduled slot. ADR
continues to manage the rate. [Payload capacity and radio troubleshooting](docs/lorawan-field-validation.md#payload-capacity)

## Working with the data

Missing sensor readings appear as empty CSV fields. In the uplink, the
version-5 validity mask identifies which sensor groups are present. The
formatter also handles older version-3 and version-4 payloads.
[Payload layout](specs/capstone_lorawan_payload_reverse_spec.md#payload-contract)

CSV timestamps use Malaysia time (UTC+8) when a valid DS3231 reading or
NTP-synchronized clock is available. Every CSV row includes `uptime_ms`.
TTN timestamps represent network reception. Use those time bases when comparing
local measurements with uplinks.

The 120-second default can exceed the TTN Sandbox airtime allowance. The field
guide covers airtime budgeting, gateway channel checks, deployment and
rollback, and a 24-hour comparison of local records and TTN delivery.
[Field validation guide](docs/lorawan-field-validation.md)

## Development

| File | Responsibility |
| --- | --- |
| [src/main.cpp](src/main.cpp) | Sensor acquisition, clock sync, SD logging, and payload encoding |
| [src/rak3172.cpp](src/rak3172.cpp) | ESP32 UART, FreeRTOS task, and queues |
| [src/rak-modem.cpp](src/rak-modem.cpp) | RUI3 command handling, session recovery, uplinks, and diagnostics |
| [include/RakModem.h](include/RakModem.h) | Uplink cadence, LinkCheck, and recovery settings |
| [ttn-uplink-decoder.js](ttn-uplink-decoder.js) | TTN uplink decoding |

Run the host checks from the repository root with Python 3, Node.js, and
`clang++` or a compatible compiler selected with `CXX`. The C++ checks use
address and undefined-behavior sanitizers.

```sh
python3 test/test-firmware.py
python3 test/test-rak-recovery.py
node test/test-ttn-uplink-decoder.js
```
