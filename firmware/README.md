# Firmware

Two versions are included:

- `isel_tracker/`: **v1.1-OPT**, the firmware used without changes in the field campaign and in
  the long-term operation (June to December 2026).
- `isel_tracker_v1.2_test/`: **v1.2-TEST**, the firmware of the controlled experiments of
  December 2026 (see the section at the end of this file).

The rest of this section describes v1.1-OPT.

Arduino sketch for the Heltec Wireless Tracker V1.1 (ESP32-S3FN8, SX1262, UC6580).
Code comments are in Portuguese.

## Build

1. Install the Arduino IDE and the board package **Heltec ESP32 Series Dev-boards**
   (it provides `LoRaWan_APP.h` and `HT_TinyGPS++.h`).
2. Select the board **Wireless Tracker** and, in the Tools menu, the LoRaWAN region
   **REGION_EU868** (`ACTIVE_REGION` in the code comes from this setting).
3. Copy `isel_tracker/secrets.example.h` to `isel_tracker/secrets.h` and fill in the
   DevEUI, JoinEUI and AppKey of your TTN device (OTAA).
4. Open `isel_tracker/isel_tracker.ino`, compile and upload.

## Operation

Each wake-up runs one cycle of a finite state machine, INIT → JOIN → SEND → CYCLE → SLEEP:

- Wake-up sources: LIS3DH INT1 (GPIO6, ext1) or RTC timer.
- The LoRaWAN session (DevAddr, session keys, frame counters) is stored in RTC memory after
  the first OTAA join and restored on every wake-up; a new join happens only after a cold
  boot or a lost session.
- Motion wake-ups are confirmed in software from the accelerometer FIFO; false positives
  return to sleep without transmitting.
- While moving, the GNSS supply (Vext) is held on between reports so that fixes are warm
  starts; it is cut when the device stops or the next sleep exceeds 600 s.
- If no fix is obtained, a status payload (0xA0) is sent with the wake-up cause, battery and
  diagnostics.

## Main parameters

| Define | Value | Role |
|---|---|---|
| `GPS_TIMEOUT_S` | 100 s | GNSS acquisition limit per cycle |
| `GPS_TIMEOUT_EARLY_S` | 30 s | early abort if no satellite ≥ 20 dB-Hz |
| `GPS_MIN_SATS` | 4 | satellites required to accept a fix |
| `GPS_CACHE_MAX_S` | 3600 s | maximum age of a cached position |
| `GPS_KEEP_WARM_IN_MOTION` / `GPS_WARM_MAX_SLEEP_S` | true / 600 s | keep the receiver warm while moving |
| `MIN_SLEEP_S` | 420 s | motion debounce (15 s after a failed cycle) |
| `SLEEP_DURATION_S` | 18 000 s | base heartbeat (5 h), widened to 12 h and 24 h when idle |
| `JOIN_TIMEOUT_MS` / `JOIN_MAX_RETRIES` | 60 s / 1 | one join attempt per cycle |
| `ACCEL_INT_THS_LSB` / `ACCEL_INT_DUR` | 8 (128 mg) / 5 (100 ms) | LIS3DH interrupt, 50 Hz low-power, ±2 g |
| `MOTION_VERIFY_P2P_THRESHOLD` / `_AXIS_THRESHOLD` | 3000 / 1500 counts | software motion check |
| `WDT_TIMEOUT_S` | 300 s | hardware watchdog |
| Data rate | DR2 (SF10/BW125), ADR off | fixed SF for a mobile node |

The change list in the header comment of the sketch describes the changes from v1.0 made
during development; the values in force are the `#define`s above.

## Payloads

| Field | Encoding | 0xA1 (position, 34 B) | 0xA0 (status, 23 B) |
|---|---|---|---|
| Header | uint8 | byte 0 | byte 0 |
| Wake-up cause | uint8 | byte 1 | byte 1 |
| Battery voltage | uint16, mV | bytes 2–3 | bytes 2–3 |
| Latitude, longitude | int32, degrees × 10⁶ | bytes 4–11 | – |
| Altitude, satellites | int16 (m), uint8 | bytes 12–14 | – |
| TTFF, join duration | uint16 (s) | bytes 15–18 | – |
| Downlink RSSI, SNR | int8 (dBm), int8 (dB × 4) | bytes 19–20 | – |
| Counters and diagnostics | mixed | bytes 21–33 | bytes 4–22 |

All fields are big-endian. `server/ttn/decoder.js` is the reference implementation.

## Test firmware v1.2 (controlled experiments, December 2026)

`isel_tracker_v1.2_test/isel_tracker_v1.2_test.ino` is based on v1.1-OPT and behaves like it with
`TEST_MODE = TEST_MODE_NORMAL`, `TEST_ALERT_FIRST = 0` and `TEST_MIN_SLEEP_S = 420`, except for the
changes listed in `CHANGELOG.md`. Built with the Heltec-esp32 Arduino board package 3.3.8 and the
Heltec ESP32 Dev-Boards library 2.1.6 (the exact versions used to build v1.1-OPT in June 2026 were
not recorded). Use `server/ttn/decoder_v1.6.js` as the TTN payload decoder.

Configurations used in the experiments (only these `#define`s change):

| Experiment | `TEST_MODE` | `TEST_ALERT_FIRST` | `TEST_MIN_SLEEP_S` | `GPS_KEEP_WARM_IN_MOTION` |
|---|---|---|---|---|
| Paired alert-first / GNSS-first trip starts, positioning on routes | `TEST_MODE_NORMAL` | 2 (alternate) | 180 | true |
| Phase currents at the battery terminals and at USB | `TEST_MODE_E0_PHASES` | 0 | 420 | true |
| Park-and-ride cycle, receiver kept powered while riding | `TEST_MODE_NORMAL` | 0 | 420 | true |
| Park-and-ride cycle, receiver powered down between reports | `TEST_MODE_NORMAL` | 0 | 420 | false |
| GNSS acquisition by power regime (static) | `TEST_MODE_E2_GNSS` | 0 | 420 | true |
| SF7/SF10/SF12 comparison | `TEST_MODE_E7_SF` | 0 | 420 | true |

`TEST_MODE_E4_MOTION` (motion detection with disturbances) is implemented but the corresponding
experiment was not carried out.
