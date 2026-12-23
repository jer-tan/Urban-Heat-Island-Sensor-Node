# Wi-Fi API telemetry

Replace the RAK3172/LoRaWAN transport in `src/main.cpp` with Wi-Fi HTTPS POSTs
to `https://fcri-putrajaya-showcase.vercel.app/api/showcase-uhi`, using bearer
authentication and the `{ "device_id": "...", "data": { ... } }` envelope.
The user selected descriptive fields for all eight sensors.

Keep sensor acquisition, pin assignments, SD logging every 60 seconds, Malaysia
RTC/NTP synchronization, and the 120-second upload interval. Send a fresh sample
on connection/reconnection. Represent unavailable/nonfinite readings as `null`;
use SHT45, then MCP9808/BME280 as available for the canonical air temperature,
and SHT45/BME280 for humidity. Include raw sensor values and validity flags.
There is no battery measurement, so omit `battery_v`.

Use the ESP32 framework's HTTP client and certificate bundle for verified TLS.
Configure Wi-Fi, token, URL, and device ID through an optional ignored
`include/secrets.h`, with a checked-in example. Retry Wi-Fi connections and
future samples after failures; do not replay ambiguous failed POSTs or backfill
SD records. Log status/error codes without logging credentials.

Uploads respect the existing wind sampler's 250 ms minimum interval after
startup or SD sampling, so adjacent reads do not invalidate wind telemetry.

Direct HTTPS is the selected approach because it matches the supplied API.
A LoRa gateway or a dual transport would retain hardware and protocol behavior
the requested replacement no longer needs. API acceptance of additional fields
requires a device/server check; the endpoint implementation is not in this project.
