# LoRaWAN reliability and field validation

## What the firmware investigation established

The original `src/rak3172.cpp` scheduled one LinkCheck every 30 locally
completed uplinks. `include/RakLinkHealth.h` treated a reported failure and
an expired answer alike. Three misses moved the connection into forced OTAA
recovery, even when `AT+NJS=?` still returned 1. The original code reproduced
this in the host UART harness at exactly 90 completed uplinks. At 120 seconds
per uplink that is 10,800 seconds, or three hours, before the extra recovery
delay. This is the leading explanation for the repeated field resets near
FCnt 90. Match a fresh TTN join and a changed session ID to each reset to
confirm it. An ESP32 boot, modem boot or isolated counter discontinuity has
different evidence.

The original UART code also waited the full response window for every command,
searched one accumulated string for fragments such as `OK` and `TX_DONE`, and
stopped attributing a send after 12 seconds. An early terminal incurred
unnecessary wait time. A delayed completion could be missed or mixed into a
later response. Its only application send retry followed an explicit busy
reply. It did not retry an accepted send upon a TX event timeout.

The initial 147/581 (25.30%) and later 239/385 (62.08%) ratios use expected
frame-counter positions. Some of those positions could represent control
traffic, counter/session boundaries, or an unobserved application attempt.
Compare raw RF observations and local send records before assigning a cause
to an individual gap.

| Ranked explanation for the delivery observations | Evidence that would distinguish it |
| --- | --- |
| The live device channel set and concentrator overlap on only two frequencies | 252 receptions at 923.2 MHz and 208 at 923.4 MHz are compatible with two-of-eight reception and a roughly 25% first-attempt result. A reference receiver must see this node on the other assigned frequencies while the deployment gateway consistently misses them. A two-channel profile or incomplete channel negotiation can also produce that frequency histogram. |
| Network-managed MAC repetitions improve the later result | The first timing group is 97/385 (25.19%). The 78 and 64 later receptions increase total delivery. Look for one UART `SEND` and multiple RF packets with the same session and FCntUp, plus the negotiated NbTrans. TTN deduplication can hide copies at the application layer. |
| Local payload rejection, UART faults, interference, forwarding or server rejection contribute gaps | Look for absent or rejected sends, operations without terminal events, CRC/noise changes, or a break between concentrator, forwarder, gateway server and network server logs. Median RSSI around −79 dBm and SNR around +13 dB describe the frames that were received. |

## AS923-1 and the RUI3 interface

- The RUI3 manual assigns `AT+BAND=8` to AS923-1. The firmware queries
  `AT+VER=?` and reads the band back with `AT+BAND=?`. Compare the version in
  the boot log with the release notes and the installed module variant. The
  project files do not identify the flashed RUI3 release. On a bench UART with
  the ESP32 task disconnected, `AT+BAND?` can confirm the installed help text.
  Avoid capturing a full provisioning transcript, which can include secrets.
  [RUI3 band command](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/#atband),
  [RAK firmware releases](https://docs.rakwireless.com/release-notes/rui3/2026/).
- The documented getters used here expose DR, transmit-power **index**, RX1
  and RX2 delays, RX2 data rate and RX2 frequency. The reviewed AT interface has no
  documented AS923 getter for the active uplink list/mask, per-uplink RF
  frequency, FCntUp, current dwell setting, remaining application payload
  capacity, or current NbTrans. `MASK`, `CHE` and `CHS` are documented for
  other regions. The modem retains its regional hopping and MAC settings.
  [RUI3 network management and regional commands](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/#lorawan-network-management).
- The AS923-1 default join frequencies are 923.2 and 923.4 MHz. A
  frequency-type join-accept CFList can supply up to five extra frequencies.
  Additional channel definitions can arrive through `NewChannelReq`.
  `LinkADRReq` can change the enable mask for defined channels along with
  data rate, transmit power and NbTrans. Which settings are installed depends
  on the profile, MAC exchanges and the modem accepting the commands. Check
  `NewChannelAns`, `LinkADRAns` and current/desired MAC parameters at TTN.
  [LoRaWAN link layer, sections 4.3.1, 5.2, 5.6 and 6.2](https://resources.lora-alliance.org/technical-specifications/ts001-1-0-4-lorawan-l2-1-0-4-specification),
  [AS923 regional parameters, sections 2.10.2–2.10.6](https://resources.lora-alliance.org/technical-specifications/rp002-1-0-4-regional-parameters).
- If TTN is configured with the published Malaysia/Singapore `AS_920_923`
  plan, compare these eight 125 kHz channels to the **effective** concentrator
  configuration in MHz. They are 922.0, 922.2, 922.4, 922.6, 922.8, 923.0,
  923.2 and 923.4. Verify the specific frequency-plan ID on the device and
  gateway, any custom plan, the gateway's receiver bandwidth and radio/IF
  offsets, the RX1/RX2 transmit path and the serving TTN cluster. On ChirpStack
  Gateway OS inspect Concentratord `multi_sf_channels` or the equivalent
  settings of the running forwarder. If only two or incorrect channels overlap,
  align the gateway and TTN to the same authorised plan. A TTN plan name alone
  does not configure a locally provisioned UDP gateway's receiver.
  [TTN plan index](https://github.com/TheThingsNetwork/lorawan-frequency-plans/blob/master/frequency-plans.yml),
  [AS_920_923 plan](https://github.com/TheThingsNetwork/lorawan-frequency-plans/blob/master/AS_920_923.yml),
  [ChirpStack Concentratord configuration](https://www.chirpstack.io/docs/chirpstack-concentratord/configuration.html),
  [ChirpStack Gateway OS setup](https://www.chirpstack.io/docs/chirpstack-gateway-os/getting-started.html).
- RAK lists the RAK3172 as LoRaWAN 1.0.4 compliant. Under that specification,
  NbTrans applies to unconfirmed uplinks as well as
  confirmed uplinks. The Things Stack ADR can adapt it in response to inferred
  loss. In its default MAC configuration RX1 is 5 seconds after uplink end
  and RX2 follows 1 second later, so roughly six-second spacing is plausible
  for a repeated transmission after RX2. Airtime, radio scheduling, MAC/PHY
  revision and the configured delays affect the spacing. RUI3 documents
  `AT+RETY` for confirmed retries. The firmware leaves MAC repetition to
  the modem and network. Capture same-FCnt copies with RF timestamps, negotiated
  NbTrans and the UART transcript before attributing either timing group.
  [RAK3172 datasheet](https://docs.rakwireless.com/product-categories/wisduo/rak3172-module/datasheet/),
  [LoRaWAN NbTrans definition](https://read.uberflip.com/i/1428395-ts001-1-0-4-lorawan-l2-1-0-4-specification/30),
  [TTS ADR](https://www.thethingsindustries.com/docs/concepts/features/lorawan/adr/),
  [TTS MAC settings](https://www.thethingsindustries.com/docs/hardware/devices/configuring-devices/mac-settings/),
  [RUI3 RETY](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/#atrety).

### Payload capacity

Version 5 remains 36 application bytes on FPort 10. Existing numeric rounding,
saturation and validity bits remain compatible with the TTN formatter and
LoraNOC. Saturation now emits a serial diagnostic with the affected byte offset.

| AS923 data rate | Application bytes with 400 ms uplink dwell, before FOpts | With dwell disabled, before FOpts |
| --- | ---: | ---: |
| DR0–DR1 | Unavailable | 51 |
| DR2 | 11 | 115 |
| DR3 | 53 | 115 |

At DR3 with 400 ms dwell, 36 bytes plus all 15 possible FOpts bytes still fit.
Use the modem's current DR and the TTN current MAC parameters, including
`TxParamSetupReq` and `TxParamSetupAns`, to verify dwell. The default firmware
logs dwell as unknown and delegates final acceptance to the modem. Selecting
`ms400` after verification enables the DR0–2 preflight. At a low DR with
unknown dwell, the modem may return a parameter/size error. Either rejection
skips the complete uplink and allows the independent sensor logger to continue.
If a fresh read still shows DR2 at the next scheduled slot, the host tries
`AT+DR=3` once per observed session and reads back the result. ADR stays
enabled. The field node with RUI3 4.0.6 reported two consecutive such
rejections after a successful join. If `dr_bootstrap` leaves the device at
DR2, inspect the TTN profile and `LinkADRReq` / `LinkADRAns` exchange.
[RP002 AS923 capacity table](https://read.uberflip.com/i/1479525-rp002-1-0-4-regional-parameters/69),
[RUI3 data rate](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/#atdr),
[TTS dynamic ADR](https://www.thethingsindustries.com/docs/concepts/features/lorawan/adr/#dynamic-mode).

### LinkCheck and session evidence

`AT+LINKCHECK=0` clears the setting, `=1` requests it on the next payload, and
`=2` requests a check on every payload. The RUI3 manual shows comma-separated
reports, with 0 for success and nonzero for failure. Its asynchronous event
table also lists colon-separated reports, with 1 for success and 2 for failure.
The parser validates both formats and associates a check only with an accepted
send and its local completion. It records reported failure, missing report
after local completion, and local cancellation separately.

The modem supplies no operation identifier in these events. The host keeps a
single radio operation outstanding, ignores completions before AT acceptance or
outside the operation window, guards subsequent sends after ambiguity, and
disarms and delays checks after cancellation or expiry. The modem must still
accept any subsequent send. Arbitrarily delayed or reordered UART output beyond
these guards cannot be attributed reliably. Check that behaviour against the
version logged in the field. [RUI3 LinkCheck and asynchronous events](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/#atlinkcheck).

## Configuration and diagnostics

The defaults live in `include/RakModem.h`. `src/rak3172.cpp` applies and
bounds the timing values at build time.

| Setting | Default | Rationale |
| --- | --- | --- |
| `sendIntervalMs` | 120,000 | Retains deployment cadence. Each slot takes the latest sample from the one-item queue. |
| `linkCheckEveryUplinks` | 120 | About six requests per steady 24 hours, leaving capacity for other downlinks. Set to 0 to disable. |
| `atTimeoutMs` | 1,500 | Short bound for a terminal AT line at 115200 baud. Commands return on a complete terminal response. |
| `joinTimeoutMs` | 45,000 | Room for a single asynchronous join and delayed events. A typed NJS query verifies the result. |
| `txTimeoutMs` | 105,000 | Host attribution window. At the common six-second RX2 timing, up to 15 Class A rounds at 400 ms each take about 96 seconds before scheduling and window overhead. Longer RX delays or MAC backoff can exceed 105 seconds. The host records an ambiguous outcome and never resubmits that frame. |
| `lateEventGuardMs` | 20,000 | Allows late UART output after an ambiguous TX or join. A completed TX also has a short RX2-based guard. |
| `tryDr3AfterDr2Rejection` | On | One attempt to use the lowest data rate that fits v5 when a capacity rejection leaves the modem at AS923 DR2. ADR continues to manage the link. |
| Busy retry | One after 3–4 seconds | The modem explicitly rejected this operation. Further attempts wait for the next sample slot. |
| Control-status retry | 5 s to 60 s with jitter | A missing or malformed NJS triggers read-only recovery. A tagged probe separates a lost AT response from the next command. |
| `joinRetryInitialMs` / `joinRetryMaximumMs` | 60 s to 2 h with jitter | One modem attempt per period. The longer ceiling leaves airtime headroom during multi-day join outages, and includes jitter. |
| Stale-session recovery | Off by default, 24 h and at least six failed/expired eligible checks | Log the suspicion first. If enabled, permit one forced attempt per outage while NJS still reports joined. A valid downlink, successful check or verified new session can clear suspicion. |

At the retry ceiling the shortest wait is 108 minutes. Even 14 attempts at
roughly 0.37 seconds each for a standard AS923 DR2 JoinRequest use about
5.2 seconds of airtime. Confirm the modem's own radio backoff and join airtime
in the field. [LoRaWAN retransmission backoff](https://read.uberflip.com/i/1428395-ts001-1-0-4-lorawan-l2-1-0-4-specification/48).

A valid retained session has an observation timestamp. A verified in-window
`JOINED` event supplies an establishment timestamp. A join inferred from a
transition in NJS is logged separately with an unknown exact establishment
time. Missing UART replies preserve the prior session while the task retries.
Explicit loss initiates OTAA. Matching persistent settings and credentials are
left in place. Changing a verified band, join mode or OTAA identity can require
a new session. An unreadable credential readback on a joined modem is logged as
unavailable and requires bench verification if the credentials were changed.

Radio task `LORA` records carry monotonic ESP32 uptime in milliseconds. Use the
`boot` record and reset reason to segment logs. `seq` counts taken application
samples. Busy retry keeps that sequence. `send_attempt` includes the request
and sample-queue times, DR and terminal result. `send_accepted` is modem
acceptance. `local_tx_done` is a modem event. `network_downlink` and successful
`linkcheck` are evidence of a received network response. TTN's accepted
application events are the evidence of FPort 10 delivery. `radio` uses −1 for
unavailable numeric settings and labels unavailable channel, counter and
repetition data. In AS923, index 0 represents the modem's maximum configured
EIRP, so map the index using the active regional settings.

The radio task sends copies of its structured records to a bounded queue.
The sampling loop appends them to `/lorawan.log` after a successful
`/sensor_readings.csv` append and closes each SD file in the same task.
`sd_queue_dropped` reports queue overflow when logging can resume. Capture
serial if SD is unavailable. The existing sensor loop takes additional
30-second console samples, so a 120-second send can select a sample between
CSV rows. Match timestamps and values with that sampling cadence in mind.

### UART startup timeouts

The host sends a short `AT` attention probe after idle before it starts an AT
exchange. When the first command wakes a sleeping modem and receives no reply,
the host follows it with a tagged read-only probe. A bare `OK` is insufficient
to synchronize a timed-out command. The parser recognizes an exact command echo
terminated by CR before the reply. The `echo` diagnostic records that match
without recording the echoed text. [RUI3 AT commands and low-power modes](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/).

- `uart_open result=ready` means the ESP32 installed the UART driver.
- Repeated `uart_sync` timeouts with `rx_bytes=0` mean no bytes reached the
  ESP32 during those probes. Check the RAK3172 supply and common ground, and
  verify ESP32 GPIO17 goes to the modem's UART2 RX and GPIO18 to its UART2 TX.
  A 3.3 V USB-UART adapter can probe the modem with `AT` and `AT+VER=?` at
  115200 8N1 with the ESP32 UART lines disconnected.
- A timeout with `untagged_ok=1` means a terminal `OK` arrived without the
  expected query value. `malformed` counts invalid lines received during the
  probe. Save the corresponding read-only AT transcript to check the reply
  format. [RAK3172 UART pinout](https://docs.rakwireless.com/product-categories/wisduo/rak3172-module/interface-access/).

## Deployment and rollback

1. Archive the deployed ESP32 release and its build environment privately.
   Export the comparison logs and record the module, TTN device profile and
   gateway configuration. Preserve the ignored `include/secrets.h` and the
   current modem state. Record the baseline firmware identity and test window.
2. Build with `pio run -e esp32-s3-devkitc-1` and run the three host checks
   listed in the README. Flash only the ESP32 with the same PlatformIO target
   and capture the 115200-baud startup log. Verify the reported RUI3 version,
   local session status, Class A/ADR/unconfirmed mode, FPort 10 in TTN and
   both SD files. An ESP32 reboot with the modem powered is a useful retained
   session check. Export serial/SD and TTS logs from this bench pass.
3. To roll back, preserve the logs, then flash the archived ESP32 image with
   its original partition layout or upload the original build. Retain the
   same gateway and TTN profile and credentials. Compare TTN join/session and
   counter events after rollback. The original ESP32 startup configuration may
   itself restart or rejoin the modem, so mark the rollback time in the study.

## 24-hour outdoor comparison

**Airtime constraint.** At SF7/BW125, explicit header, CRC, CR 4/5 and an
eight-symbol preamble, a 36-byte application payload plus 13 LoRaWAN bytes
takes about 97.5 ms before any FOpts. At 720 slots that is about 70 seconds
of transmit airtime per day with one copy per slot, or 211 seconds with three
copies. At SF9/BW125 the same single copy takes about 329 ms. Joins, MAC-only
frames, and slower rates add to the budget. TTN Sandbox allows 30 seconds of
uplink airtime and ten downlinks per node per day. Run the 120-second A/B test
on an authorised private network with the equivalent TTS plan, profile and
formatter. For a public Sandbox comparison, lengthen **both** builds' intervals
to fit the measured worst-case airtime and reserve room for joins and ADR.
At SF7, about 281 seconds with a single copy or 843 seconds with three copies
would use the entire uplink allowance without that reserve. Verify applicable
Malaysian conditions for the actual radio class and site separately.
[TTN fair-use policy](https://www.thethingsnetwork.org/docs/lorawan/duty-cycle/#fair-use-policy),
[Malaysia MCMC Short Range Devices specification](https://www.mcmc.gov.my/skmmgovmy/media/General/pdf/Short-Range-Devices-Specification.pdf).

Run each build for 24 hours under the same gateway and device configuration,
at the same site with the same antenna orientation, battery/regulator and
sensor load. Use sequential runs on the same node or equivalent nodes with
distinct OTAA identities and swap their positions for a repeat. Keep gateway,
TTS and logger clocks aligned to UTC. Record boot time, all joins and any power
interruptions. Export gateway concentrator and forwarder data continuously,
plus the gateway, end-device and application event streams in TTS. Collect
`sensor_readings.csv`, `lorawan.log` and serial. Convert Malaysia CSV timestamps
from UTC+8 and use uptime to align rows within each boot. For the original
build, capture its ESP32 logs and, if needed, its send/status UART window
using a bench or passive capture with credentials omitted.

| Measure | How to compare |
| --- | --- |
| Expected application count | 720 slots per complete 24 h at 120 s. For an adjusted interval, divide 86,400 seconds by that interval and account explicitly for capture edges. Tabulate queued samples, skipped slots, actual AT attempts, unique sequences accepted, and local TX completion separately. |
| TTN unique uplinks and PDR | Filter FPort 10 and 36-byte version 5, and deduplicate by device, `session_key_id` and `f_cnt`. Report unique divided by scheduled slots, and unique divided by locally accepted sample sequences where UART coverage permits. The second ratio measures post-acceptance delivery and can include local MAC failures. Record backend deliveries separately. |
| Counter continuity and sessions | Plot FCntUp by UTC with joins and boots marked. Count gaps within each session, the number of sessions and rejoins, and each observed duration. A single 24-hour run can cross both FCnt 90 and 450. Report terminal resets or repeated three-hour boundaries explicitly. |
| Channel distribution and reception timing | Count gateway RF observations by frequency and DR, plus the first accepted copy per frame at TTN. Group RF copies by session and FCntUp. Plot RF time relative to local send request and between copies. Split 0/6/12 s groups by RX2 delay, DR, session, gateway, NbTrans and whether the same frame was observed more than once. Use RF timestamps for this comparison and server receive times to measure backhaul delay. |
| LinkCheck and downlinks | Count armed, successful, failed, expired and cancelled checks. Compare link margin and gateway count for successful checks, and TTN scheduled/sent downlinks and forwarder transmit acknowledgments for misses. Report how many successful uplinks occur without a LinkCheck response. |
| Airtime and energy | Sum estimated airtime per RF copy, including joins and MAC-only frames. TTN `consumed_airtime` covers observed frames. Use the reference receiver or radio current trace for copies the deployment gateway missed. Estimate TX charge in mAh as measured mean TX mA multiplied by TX seconds divided by 3,600. For example, measured 40 mA would imply about 0.78 mAh/day for 70 seconds of TX or 2.34 mAh/day for 211 seconds. Record RX-window charge and full-board battery-rail current separately, including ESP32, sensors, Wi-Fi and SD. |
| Local data completeness | Expect about 1,440 SD environmental rows per 24 hours at 60 seconds after startup, plus any initial row at the window edge. Compare gaps and sensor validity with serial and the TTN subset. Match the v5 values and local sample-queue time to the nearest appropriate CSV or 30-second serial sample. |

The Things Stack exports FCnt, session identifier, RF settings, gateway
metadata and airtime in application records. Save a sanitised projection of
these fields and the event timeline. Keep key material out of study exports.
[TTS uplink data format](https://www.thethingsindustries.com/docs/integrations/data-formats/).

### Isolating the failing stage

| Observation | Next distinction |
| --- | --- |
| Expected slot has no SEND, the AT command is rejected, or the modem/ESP32 restarts | Use SD and UART to isolate firmware scheduling, data rate/payload capacity, UART frame errors or a brownout. Scope the modem and ESP32 supply during TX if boot banners or reset reasons align with gaps. |
| A reference receiver sees the same node on plan frequencies missing at the deployment gateway | Compare effective channel/IF and bandwidth configuration. Check reception on the same frequencies with a known-good node. Correct the gateway plan and confirm the device's negotiated TTN channel set. |
| Both receivers see intermittent CRC failures or time/frequency-dependent degradation with correct configuration | Compare a known-good node and inspect interference, gateway TX overlap, antenna/feedline, weather and installation. Use RF or spectrum capture and compare by channel, time and RSSI/SNR. |
| Concentrator receives the frame, but TTS gateway sees intermittent or delayed traffic | Compare packet-forwarder send and acknowledgment logs, cluster destination, gateway ID, Internet/LTE uptime and measured clock/backhaul latency. Check the downlink return path and gateway transmit acknowledgments separately. |
| TTS gateway sees the packet, but the end device or application does not | Inspect Network Server drop reasons and session/profile state, including region, MAC/PHY versions, MIC or FCnt validation and duplicates. If the network accepts it, check FPort, decoder and LoraNOC delivery independently. |
| Application delivery is healthy while LinkCheck answers are scarce | Correlate LinkCheck requests and TTN RX1/RX2 scheduling with gateway transmit acknowledgments and RUI3 receive diagnostics. Check the intended downlink frequency/DR/delay and gateway transmit budget. |

[ChirpStack gateway connection troubleshooting](https://www.chirpstack.io/docs/guides/connect-gateway.html),
[TTS device troubleshooting](https://www.thethingsindustries.com/docs/hardware/devices/troubleshooting/).

## Technical references

- [RAKwireless RUI3 AT Command Manual](https://docs.rakwireless.com/product-categories/software-apis-and-libraries/rui3/at-command-manual/), [RAK3172 modem guide](https://docs.rakwireless.com/product-categories/wisduo/rak3172-module/lorawan-modem-at-commands/), [RAK3172 datasheet](https://docs.rakwireless.com/product-categories/wisduo/rak3172-module/datasheet/) and [RUI3 release notes](https://docs.rakwireless.com/release-notes/rui3/2026/).
- [LoRa Alliance TS001-1.0.4 link layer](https://resources.lora-alliance.org/technical-specifications/ts001-1-0-4-lorawan-l2-1-0-4-specification) and [RP002-1.0.4 regional parameters](https://resources.lora-alliance.org/technical-specifications/rp002-1-0-4-regional-parameters).
- [TTN AS_920_923 channel plan](https://github.com/TheThingsNetwork/lorawan-frequency-plans/blob/master/AS_920_923.yml), [TTN fair-use policy](https://www.thethingsnetwork.org/docs/lorawan/duty-cycle/#fair-use-policy), [TTS ADR](https://www.thethingsindustries.com/docs/concepts/features/lorawan/adr/) and [TTS MAC settings](https://www.thethingsindustries.com/docs/hardware/devices/configuring-devices/mac-settings/).
- [ChirpStack Gateway OS](https://www.chirpstack.io/docs/chirpstack-gateway-os/getting-started.html), [Concentratord settings](https://www.chirpstack.io/docs/chirpstack-concentratord/configuration.html), [Arduino ESP32 UART](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/serial.html) and [MCMC Short Range Devices specification](https://www.mcmc.gov.my/skmmgovmy/media/General/pdf/Short-Range-Devices-Specification.pdf).
