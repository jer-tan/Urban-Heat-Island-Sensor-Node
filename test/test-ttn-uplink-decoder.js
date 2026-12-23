const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

const source = fs.readFileSync("ttn-uplink-decoder.js", "utf8");
const formatter = {};
vm.runInNewContext(source, formatter);

function appendU16(bytes, value) {
  bytes.push((value >>> 8) & 0xff, value & 0xff);
}

function appendI16(bytes, value) {
  appendU16(bytes, value & 0xffff);
}

function decode(bytes, fPort = 10) {
  return JSON.parse(JSON.stringify(formatter.decodeUplink({ bytes, fPort })));
}

const payload = [3, 0x7f, 0];
appendI16(payload, -1234); // SHT45: -12.34 C
appendU16(payload, 5678);  // SHT45: 56.78 %RH
appendI16(payload, 2456);  // GY-906 ambient: 24.56 C
appendI16(payload, 3567);  // GY-906 object: 35.67 C
appendI16(payload, -123);  // BME280: -1.23 C
appendU16(payload, 4567);  // BME280: 45.67 %RH
appendU16(payload, 10132); // BME280: 1013.2 hPa
appendI16(payload, -1001); // MPU-6050 accel X: -1.001 g
appendI16(payload, 2);     // MPU-6050 accel Y: 0.002 g
appendI16(payload, 999);   // MPU-6050 accel Z: 0.999 g
appendI16(payload, -1234); // MPU-6050 gyro X: -12.34 dps
appendI16(payload, 5678);  // MPU-6050 gyro Y: 56.78 dps
appendI16(payload, -1);    // MPU-6050 gyro Z: -0.01 dps
appendI16(payload, 2650);  // MPU-6050: 26.50 C
appendU16(payload, 2026);
payload.push(9, 2, 15, 34, 56);
appendI16(payload, -25);   // DS3231: -0.25 C
appendU16(payload, 9876);  // Solar radiation: 987.6 W/m2
appendU16(payload, 1234);  // Wind speed: 12.34 m/s

assert.equal(payload.length, 44);
assert.deepEqual(decode(payload), {
  data: {
    payload_version: 3,
    valid: {
      sht45: true,
      gy906: true,
      bme280: true,
      mpu6050: true,
      ds3231: true,
      solar_radiation: true,
      wind_speed: true
    },
    sht45: {
      temperature_c: -12.34,
      relative_humidity_percent: 56.78
    },
    gy906: {
      ambient_temperature_c: 24.56,
      object_temperature_c: 35.67
    },
    bme280: {
      temperature_c: -1.23,
      relative_humidity_percent: 45.67,
      pressure_hpa: 1013.2
    },
    mpu6050: {
      acceleration_g: { x: -1.001, y: 0.002, z: 0.999 },
      gyroscope_dps: { x: -12.34, y: 56.78, z: -0.01 },
      temperature_c: 26.5
    },
    ds3231: {
      rtc_datetime_myt: "2026-09-02T15:34:56+08:00",
      time_valid: true,
      temperature_c: -0.25
    },
    solar_radiation: { irradiance_w_m2: 987.6 },
    wind: { speed_m_s: 12.34, speed_km_h: 44.42 }
  }
});

const compactPayload = [4, 0x3f];
appendI16(compactPayload, -1234); // SHT45: -12.34 C
appendU16(compactPayload, 5678);  // SHT45: 56.78 %RH
appendI16(compactPayload, 2456);  // GY-906 ambient: 24.56 C
appendI16(compactPayload, 3567);  // GY-906 object: 35.67 C
appendI16(compactPayload, -123);  // BME280: -1.23 C
appendU16(compactPayload, 4567);  // BME280: 45.67 %RH
appendU16(compactPayload, 10132); // BME280: 1013.2 hPa
appendI16(compactPayload, -1001); // MPU-6050 accel X: -1.001 g
appendI16(compactPayload, 2);     // MPU-6050 accel Y: 0.002 g
appendI16(compactPayload, 999);   // MPU-6050 accel Z: 0.999 g
appendI16(compactPayload, -1234); // MPU-6050 gyro X: -12.34 dps
appendI16(compactPayload, 5678);  // MPU-6050 gyro Y: 56.78 dps
appendI16(compactPayload, -1);    // MPU-6050 gyro Z: -0.01 dps
appendI16(compactPayload, 2650);  // MPU-6050: 26.50 C
appendU16(compactPayload, 9876);  // Solar radiation: 987.6 W/m2
appendU16(compactPayload, 1234);  // Wind speed: 12.34 m/s

assert.equal(compactPayload.length, 34);
assert.deepEqual(decode(compactPayload), {
  data: {
    payload_version: 4,
    valid: {
      sht45: true,
      gy906: true,
      bme280: true,
      mpu6050: true,
      solar_radiation: true,
      wind_speed: true
    },
    sht45: {
      temperature_c: -12.34,
      relative_humidity_percent: 56.78
    },
    gy906: {
      ambient_temperature_c: 24.56,
      object_temperature_c: 35.67
    },
    bme280: {
      temperature_c: -1.23,
      relative_humidity_percent: 45.67,
      pressure_hpa: 1013.2
    },
    mpu6050: {
      acceleration_g: { x: -1.001, y: 0.002, z: 0.999 },
      gyroscope_dps: { x: -12.34, y: 56.78, z: -0.01 },
      temperature_c: 26.5
    },
    solar_radiation: { irradiance_w_m2: 987.6 },
    wind: { speed_m_s: 12.34, speed_km_h: 44.42 }
  }
});

const compactUnavailablePayload = new Array(34).fill(0);
compactUnavailablePayload[0] = 4;
const compactUnavailable = decode(compactUnavailablePayload);
assert.equal(compactUnavailable.warnings.length, 6);
assert.equal(compactUnavailable.data.valid.sht45, false);
assert.equal(compactUnavailable.data.sht45, undefined);

const unavailablePayload = new Array(44).fill(0);
unavailablePayload[0] = 3;
unavailablePayload[2] = 1;
const unavailable = decode(unavailablePayload);
assert.equal(unavailable.warnings.length, 7);
assert.equal(unavailable.data.valid.sht45, false);
assert.equal(unavailable.data.sht45, undefined);

assert.deepEqual(decode(payload, 1), {
  errors: ["Expected LoRaWAN FPort 10, received 1"]
});
assert.deepEqual(decode([]), { errors: ["Payload is empty"] });
assert.deepEqual(decode([2]), { errors: ["Unsupported payload version: 2"] });
assert.deepEqual(decode([3]), {
  errors: ["Payload version 3 must contain exactly 44 bytes"]
});
assert.deepEqual(decode([4]), {
  errors: ["Payload version 4 must contain exactly 34 bytes"]
});

const mcpPayload = compactPayload.slice();
mcpPayload[0] = 5;
mcpPayload[1] = 0x7f;
appendI16(mcpPayload, -625); // MCP9808: -6.25 C
const expectedMcp = decode(compactPayload);
expectedMcp.data.payload_version = 5;
expectedMcp.data.valid.mcp9808 = true;
expectedMcp.data.mcp9808 = { temperature_c: -6.25 };
assert.equal(mcpPayload.length, 36);
assert.deepEqual(decode(mcpPayload), expectedMcp);

for (const temperature of [0, 2525, -4000, 12500]) {
  const sample = mcpPayload.slice(0, 34);
  appendI16(sample, temperature);
  assert.equal(decode(sample).data.mcp9808.temperature_c, temperature / 100);
}

const missingMcp = mcpPayload.slice();
missingMcp[1] &= ~0x40;
const missingMcpResult = decode(missingMcp);
assert.equal(missingMcpResult.data.valid.mcp9808, false);
assert.equal(missingMcpResult.data.mcp9808, undefined);
assert.deepEqual(missingMcpResult.warnings, ["CJMCU-9808 reading unavailable"]);
assert.deepEqual(missingMcpResult.data.wind, expectedMcp.data.wind);

const allMissingV5 = new Array(36).fill(0);
allMissingV5[0] = 5;
assert.equal(decode(allMissingV5).warnings.length, 7);
for (const badLength of [1, 34, 35, 37, 44]) {
  const badPayload = new Array(badLength).fill(0);
  badPayload[0] = 5;
  assert.deepEqual(decode(badPayload), {
    errors: ["Payload version 5 must contain exactly 36 bytes"]
  });
}

console.log("TTN uplink decoder tests passed (versions 3, 4, 5)");
