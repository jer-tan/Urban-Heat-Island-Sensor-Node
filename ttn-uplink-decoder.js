// Paste this function into The Things Stack:
// Applications > your application > Payload formatters > Uplink > JavaScript.
// FPort 10: current version 5 is 36 bytes, including CJMCU-9808 temperature.
// Legacy versions 3 (44 bytes) and 4 (34 bytes) remain supported.
// ADR and LinkCheck are handled by LoRaWAN; they add no application fields.

function decodeUplink(input) {
  var bytes = input.bytes;

  if (input.fPort !== 10) {
    return {
      errors: ["Expected LoRaWAN FPort 10, received " + input.fPort]
    };
  }
  if (bytes.length < 1) {
    return {
      errors: ["Payload is empty"]
    };
  }

  var version = bytes[0];
  if (version !== 3 && version !== 4 && version !== 5) {
    return {
      errors: ["Unsupported payload version: " + version]
    };
  }
  if (version === 3 && bytes.length !== 44) {
    return {
      errors: ["Payload version 3 must contain exactly 44 bytes"]
    };
  }
  if (version === 4 && bytes.length !== 34) {
    return {
      errors: ["Payload version 4 must contain exactly 34 bytes"]
    };
  }
  if (version === 5 && bytes.length !== 36) {
    return {
      errors: ["Payload version 5 must contain exactly 36 bytes"]
    };
  }

  function u16(offset) {
    return (bytes[offset] << 8) | bytes[offset + 1];
  }

  function i16(offset) {
    var value = u16(offset);
    return value & 0x8000 ? value - 0x10000 : value;
  }

  function twoDigits(value) {
    return value < 10 ? "0" + value : String(value);
  }

  var legacy = version === 3;
  var measurementOffset = legacy ? 3 : 2;
  var solarOffset = legacy ? 40 : 30;
  var windOffset = legacy ? 42 : 32;
  var solarValidBit = legacy ? 0x20 : 0x10;
  var windValidBit = legacy ? 0x40 : 0x20;
  var validMask = bytes[1];
  var data = {
    payload_version: version,
    valid: {
      sht45: Boolean(validMask & 0x01),
      gy906: Boolean(validMask & 0x02),
      bme280: Boolean(validMask & 0x04),
      mpu6050: Boolean(validMask & 0x08),
      solar_radiation: Boolean(validMask & solarValidBit),
      wind_speed: Boolean(validMask & windValidBit)
    }
  };
  if (legacy) {
    data.valid.ds3231 = Boolean(validMask & 0x10);
  }
  if (version === 5) {
    data.valid.mcp9808 = Boolean(validMask & 0x40);
  }
  var warnings = [];

  if (data.valid.sht45) {
    data.sht45 = {
      temperature_c: i16(measurementOffset) / 100,
      relative_humidity_percent: u16(measurementOffset + 2) / 100
    };
  } else {
    warnings.push("SHT45 reading unavailable");
  }

  if (data.valid.gy906) {
    data.gy906 = {
      ambient_temperature_c: i16(measurementOffset + 4) / 100,
      object_temperature_c: i16(measurementOffset + 6) / 100
    };
  } else {
    warnings.push("GY-906 reading unavailable");
  }

  if (data.valid.bme280) {
    data.bme280 = {
      temperature_c: i16(measurementOffset + 8) / 100,
      relative_humidity_percent: u16(measurementOffset + 10) / 100,
      pressure_hpa: u16(measurementOffset + 12) / 10
    };
  } else {
    warnings.push("BME280 reading unavailable");
  }

  if (data.valid.mpu6050) {
    data.mpu6050 = {
      acceleration_g: {
        x: i16(measurementOffset + 14) / 1000,
        y: i16(measurementOffset + 16) / 1000,
        z: i16(measurementOffset + 18) / 1000
      },
      gyroscope_dps: {
        x: i16(measurementOffset + 20) / 100,
        y: i16(measurementOffset + 22) / 100,
        z: i16(measurementOffset + 24) / 100
      },
      temperature_c: i16(measurementOffset + 26) / 100
    };
  } else {
    warnings.push("MPU-6050 reading unavailable");
  }

  if (legacy && data.valid.ds3231) {
    var year = u16(31);
    var month = bytes[33];
    var day = bytes[34];
    var hour = bytes[35];
    var minute = bytes[36];
    var second = bytes[37];
    var oscillatorStopped = Boolean(bytes[2] & 0x01);

    data.ds3231 = {
      rtc_datetime_myt: String(year) + "-" + twoDigits(month) + "-" +
        twoDigits(day) + "T" + twoDigits(hour) + ":" +
        twoDigits(minute) + ":" + twoDigits(second) + "+08:00",
      time_valid: !oscillatorStopped,
      temperature_c: i16(38) / 100
    };

    if (oscillatorStopped) {
      warnings.push("DS3231 oscillator-stop flag is set; set the RTC time");
    }
  } else if (legacy) {
    warnings.push("DS3231 reading unavailable");
  }

  if (data.valid.solar_radiation) {
    data.solar_radiation = {
      irradiance_w_m2: u16(solarOffset) / 10
    };
  } else {
    warnings.push("RS485 solar-radiation reading unavailable");
  }

  if (data.valid.wind_speed) {
    data.wind = {
      speed_m_s: u16(windOffset) / 100,
      speed_km_h: Math.round(u16(windOffset) * 3.6) / 100
    };
  } else {
    warnings.push("GPIO7 wind-speed reading unavailable");
  }

  if (version === 5) {
    if (data.valid.mcp9808) {
      data.mcp9808 = {
        temperature_c: i16(34) / 100
      };
    } else {
      warnings.push("CJMCU-9808 reading unavailable");
    }
  }

  var result = { data: data };
  if (warnings.length > 0) {
    result.warnings = warnings;
  }
  return result;
}
