# Field-campaign data

`field_campaign_2026-06.jsonl`: one JSON object per received uplink, 152 uplinks logged by
Node-RED between 14 and 26 June 2026, with the device on a test bicycle in urban and
open-road use. No coordinates are included, and the identifier of the gateway installed by
the authors was replaced by `local-gw`.

| Field | Meaning |
|---|---|
| `ts` | reception timestamp logged by Node-RED (ISO 8601) |
| `f_cnt` | LoRaWAN uplink frame counter (gaps = frames not received) |
| `type` | `gps` (payload 0xA1, with position) or `alive` (payload 0xA0, status only) |
| `fix_source` | `fresh` (new fix), `cache` (reused position, TTFF = 0) or `none` |
| `gps_start` | `hot` (receiver kept powered, warm start) or `cold`; null when there was no fresh fix |
| `wake_reason` | `movimento` (accelerometer interrupt) or `timer` (heartbeat) |
| `sats` | satellites used in the fix |
| `ttff_s` | time to first fix reported by the device (s) |
| `battery_v` | battery voltage (V) |
| `gateway` | gateway with the strongest reception: `local-gw` or `packetbroker` (community peering) |
| `rssi_ul`, `snr_ul` | uplink RSSI (dBm) and SNR (dB) at that gateway |
| `n_gateways` | number of gateways that received the uplink |
| `best_rssi_ul`, `best_snr_ul` | best RSSI and SNR among the receiving gateways |
| `heartbeat_interval` | heartbeat interval in force (`5h`, `12h`, `24h`) |

Summary: 103 uplinks with position and 49 status messages; frame counters 2 to 194, so 41 of
193 frames were not received.

Correction (v1.2): `fix_source = cache` and `gps_start` are labels assigned by the back-end logger
(TTFF = 0 s was labelled as cached, TTFF ≤ 10 s as hot). The firmware invalidates the cached
position on every motion wake-up and rounds the TTFF to the nearest second, so the 21 positions
labelled `cache` are fresh fixes obtained in less than 0.5 s by a receiver kept powered. The revised
analysis (`analysis/revision/analysis.py`) infers the receiver power state from the firmware logic
and does not use these labels.

## Complete field log (v1.2 release)

`field_log_2026-06-14_to_2026-12-11.jsonl`: every uplink of the field firmware v1.1-OPT logged by
Node-RED from 14 June to 11 December 2026 (616 uplinks): the field campaign, the long-term session
until 11 August, and the period from 22 November to 11 December with the device stationary on a
desk. Same fields as above plus the radio settings (`sf`, `freq`, `airtime`) and the decoded payload
(`decoded`). Anonymisation: coordinates (`lat`, `lon`, the decoded position and the TTN location)
and the raw payload were removed; gateway identifiers were replaced by `local-gw`, `packetbroker`
or `community-gw-N`.

## Controlled experiments (December 2026)

See `experiments_2026-12/README.md`.
