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

Summary: 103 uplinks with position (82 fresh fixes: 36 warm, 46 cold; 21 cached) and 49
status messages; frame counters 2 to 194, so 41 of 193 frames were not received.
