# Capstone LoRaWAN Uplink

## Overview

The ESP32-S3 reads eight local sensor groups, serializes seven transmitted groups
into a fixed 36-byte binary payload, converts that payload to hexadecimal, and
asks a RAK3172 module to transmit it to The Things Network (TTN) on FPort 10.

## Architecture Summary

### Technology Stack

- Firmware: Arduino C++ on ESP32-S3, built with PlatformIO
- LoRaWAN modem: RAK3172 controlled with AT commands over UART
- Network: The Things Network using OTAA, Class A, and AS923-1
- Payload formatter: The Things Stack JavaScript `decodeUplink(input)` API

### Module Structure

```text
src/main.cpp                 Sensor reads, payload encoding, and transmission
ttn-uplink-decoder.js        TTN uplink payload formatter
test/test-ttn-uplink-decoder.js  Host-side decoder contract tests
```

### Data Flow

```text
Sensors -> SensorReadings -> 36-byte big-endian payload -> hexadecimal
        -> RAK3172 AT+SEND on FPort 10 -> TTN -> decodeUplink -> JSON
```

## Payload Contract

All multi-byte fields are big-endian. Signed values use two's-complement
16-bit integers.

| Bytes | Field | Encoding |
|---:|---|---|
| 0 | Payload version | `5` |
| 1 | Validity mask | Bits 0..6 correspond to the transmitted sensor groups below |
| 2..3 | SHT45 temperature | signed, C x100 |
| 4..5 | SHT45 humidity | unsigned, %RH x100 |
| 6..7 | GY-906 ambient temperature | signed, C x100 |
| 8..9 | GY-906 object temperature | signed, C x100 |
| 10..11 | BME280 temperature | signed, C x100 |
| 12..13 | BME280 humidity | unsigned, %RH x100 |
| 14..15 | BME280 pressure | unsigned, hPa x10 |
| 16..21 | MPU-6050 acceleration X/Y/Z | signed, g x1000 each |
| 22..27 | MPU-6050 gyroscope X/Y/Z | signed, dps x100 each |
| 28..29 | MPU-6050 temperature | signed, C x100 |
| 30..31 | Solar irradiance | unsigned, W/m2 x10 |
| 32..33 | Wind speed | unsigned, m/s x100 |
| 34..35 | CJMCU-9808 / MCP9808 temperature | signed, C x100 |

Validity mask bit 0 is SHT45, bit 1 GY-906, bit 2 BME280, bit 3 MPU-6050,
bit 4 solar radiation, bit 5 wind speed, and bit 6 MCP9808. The DS3231 remains available to
the local firmware, but its redundant date/time and temperature are not sent;
the network-server receive time timestamps the uplink. The decoder retains
support for legacy 44-byte version-3 and 34-byte version-4 payloads during rollout.

## Observed Functional Requirements

**OBS-LORA-001: Fixed envelope**

When sensor data is sent, the firmware shall transmit payload version 5 as
exactly 36 bytes on FPort 10. (Source: `src/main.cpp`, payload builder and
`AT+SEND` command.)

**OBS-LORA-002: Sensor validity**

When a sensor read succeeds, the firmware shall set that sensor group's bit in
the validity mask; when it fails, the bit shall remain clear and the reserved
field bytes shall contain the reading structure's zero defaults. (Source:
`src/main.cpp`, reading structures and `buildSensorPayload`.)

**OBS-LORA-003: Numeric encoding**

When a reading is serialized, the firmware shall round it to the field's scale,
saturate it to the applicable 16-bit range, and encode it big-endian. (Source:
`src/main.cpp`, `scaledI16`, `scaledU16`, and `PayloadWriter`.)

**OBS-LORA-004: RTC locality**

The DS3231 shall continue to provide local time to the firmware but shall not
consume version-5 uplink bytes. The network-server receive time shall timestamp
the transmitted sample. (Source: `src/main.cpp`, `readDs3231` and payload builder.)

**OBS-LORA-005: Formatter failures**

When FPort, payload version, or byte count differs from a supported firmware
contract, the formatter shall return a TTN decoder error. Versions 3, 4, and 5 are
supported during rollout. (Source: `ttn-uplink-decoder.js`.)

## Observed Non-Functional Requirements

### Error Handling

- Version-5 application payloads remain 36 bytes even when readings fail.
- The decoder omits the measurement object for an invalid sensor and returns a
  warning naming that sensor.
- `AT_PARAM_ERROR`, `AT_BUSY_ERROR`, and join errors are not treated as
  successful application uplinks merely because `TX_DONE` is also emitted.
- After joining, the firmware enables ADR and unconfirmed uplinks, verifies
  both settings, and queries the current data rate for diagnostics. It never
  sets a manual data rate; the LoRaWAN stack/network manages it.
- With 400 ms uplink dwell time enabled, AS923 DR2 allows at most 11 application
  bytes without FOpts, so the 36-byte payload cannot be sent at that rate.
  ADR alone does not resolve this payload constraint. Payload adaptation or a
  deployment configuration that accommodates 36 bytes is still required for
  reliable operation across the selected data rates.
- A busy application uplink is retried once after three seconds. A rejected
  payload is logged and skipped until the next scheduled sample.
- `TX_DONE` reports local transmission completion; it does not prove TTN
  received an unconfirmed uplink.
- Every 30th completed application uplink carries a one-shot LinkCheck request.
  Its result is handled across all UART reads, including buffer drains and
  fragmented lines. Only checks tied to an accepted, completed application
  transmission can increase the network-failure count.
- A LinkCheck response timeout is 60 seconds after transmission completion.
  Three consecutive failed/timed-out checks request a fresh join; a successful
  check resets the failure count. Rejected payloads do not trigger rejoining.
- Startup configuration and join failures are retried by the main loop with
  exponential delays from 60 seconds to 3600 seconds, plus up to 10% jitter.
  Each join command requests one attempt and disables auto-join on power-up.
  Configuration must be verified before telemetry is enabled.
- A reported missing session schedules recovery. An unknown join status
  schedules a later status query, without treating it as evidence of session
  loss. Existing sessions are reused unless persistent LinkCheck failure
  requires a fresh join; ordinary recovery does not reset band/channel settings.
- LoRaWAN integrity and authentication are delegated to the RAK3172/TTN path.

### Security

- OTAA credentials are stored directly in `src/main.cpp` and are sent to the
  modem during setup.
- The formatter treats the authenticated TTN frame as the payload boundary but
  still rejects unexpected ports, versions, and lengths.

## Inferred Acceptance Criteria

**AC-001: Complete uplink**

Given a 36-byte version-5 payload on FPort 10 with all validity bits set, when
TTN invokes the formatter, then all seven transmitted measurement groups are
returned with the documented units and scaling and without warnings.

**AC-002: Partial uplink**

Given a payload with a validity bit clear, when TTN invokes the formatter, then
the corresponding measurement object is omitted and a warning is returned.

**AC-003: Invalid envelope**

Given an unexpected FPort, unsupported version, or incorrect byte length, when
TTN invokes the formatter, then it returns an `errors` array and does not return
decoded data.

## Uncertainties and Questions

- No current firmware evidence defines payload versions 1 or 2, so the decoder
  intentionally accepts versions 3, 4, and 5 only.
- The solar transmitter's Modbus register and one-count scaling are noted in
  firmware as device-specific factory assumptions and must match the installed
  sensor.

## Recommendations

1. Rotate the OTAA AppKey because it is stored as source code, then move all
   LoRaWAN credentials into a non-versioned local header or build environment.
2. Update the payload version and formatter together whenever the byte layout
   changes.
3. Run `node test/test-ttn-uplink-decoder.js` before copying the formatter into
   TTN.
