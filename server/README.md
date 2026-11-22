# Server side

```
TTN application server ──(decoder.js)──> HTTP webhook ──> Node-RED ──> MQTT ──> Home Assistant
```

| File | Where it goes |
|---|---|
| `ttn/decoder.js` | TTN console → application → Payload formatters → Uplink (JavaScript). Decodes formats 0xA1 and 0xA0, de-quantizes the fields and copies latitude/longitude to the root of the object. |
| `node-red/extract_payload.js` | Function node after the HTTP-in node of the TTN webhook. Normalizes the decoded uplink and its radio metadata, computes the battery percentage and builds the device state published on the MQTT topic `isel_tracker/state`. |
| `node-red/mqtt_discovery.js` | Function node that publishes the Home Assistant MQTT Discovery configuration (21 entities). |
| `node-red/logger_jsonl.js` | Function node that appends every uplink to a JSON Lines log (the format of `data/`). |
| `node-red/battery_autonomy_flow.json` | Importable flow that estimates the remaining battery life with the energy model, keeping its history across restarts. |
| `home-assistant/dashboard.yaml` | Lovelace dashboard (raw configuration editor). Entity ids assume the device name used in `mqtt_discovery.js`. |
| `home-assistant/input_select_map.yaml` | Helper used by the dashboard map period selector. |
| `home-assistant/notification_automation.yaml` | Automation that sends a notification on every uplink. Replace `notify.mobile_app_YOUR_PHONE` with your own notify service. |

Comments in these files are in Portuguese.
