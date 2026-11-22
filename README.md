# LoRaWAN Bike Tracker

An event-driven LoRaWAN asset tracker for bicycles: firmware, server-side integration
(The Things Network, Node-RED, Home Assistant), 3D-printable enclosure, field data and
analysis scripts.

The device is built on a Heltec Wireless Tracker V1.1 (ESP32-S3, SX1262, UC6580 GNSS)
with an external LIS3DH accelerometer and a 2000 mAh Li-Po cell. It sleeps until the
bicycle moves or a heartbeat timer expires, acquires a GNSS position and reports it over
LoRaWAN (EU868, Class A, OTAA, fixed SF10) through the community network The Things
Network (TTN). No data subscription is needed.

This work was developed as the final project of the degree in Electronics,
Telecommunications and Computer Engineering at Instituto Superior de Engenharia de
Lisboa (ISEL), 2025/2026.

## Repository layout

| Folder | Contents |
|---|---|
| `firmware/` | Arduino firmware v1.1-OPT for the Heltec Wireless Tracker (see `firmware/README.md`) |
| `server/ttn/` | Payload decoder for the TTN application server |
| `server/node-red/` | Node-RED function nodes: payload extraction, MQTT Discovery, JSON Lines logger, battery-life flow |
| `server/home-assistant/` | Lovelace dashboard, map selector and notification automation |
| `hardware/` | Wiring of the accelerometer, bill of materials and the parametric 3D enclosure (OpenSCAD + STL) |
| `data/` | Field-campaign telemetry, 152 uplinks, 14 to 26 June 2026 (see `data/README.md`) |
| `analysis/` | Energy model and scripts that reproduce the figures and summaries in `results/` |
| `results/` | Generated figures and field summary |

## Main features

- Event-driven firmware: deep sleep, wake-up on accelerometer interrupt (INT1) or RTC timer,
  one finite-state-machine cycle per wake-up.
- LoRaWAN session kept in RTC memory across deep sleep, so OTAA runs once per cold boot.
- Software confirmation of motion (accelerometer FIFO) to reject false wake-ups.
- GNSS receiver kept powered while the bicycle moves (warm starts), switched off at rest.
- Adaptive heartbeat at rest: 5 h, widening to 12 h and 24 h.
- Two compact payloads: 0xA1 (34 bytes, with position) and 0xA0 (23 bytes, status),
  with energy, radio and crash-diagnostic fields.
- Home Assistant entities created automatically through MQTT Discovery.

## Key results

| Quantity | Value | Origin |
|---|---|---|
| Deep-sleep current (MCU + regulator) | 19.7 µA | measured |
| Quiescent current of the assembled device | ≈0.15 mA (accelerometer breakout LED included) | measured + estimated |
| Median time to first fix, cold / warm start | 45 s / 1 s | field |
| Uplinks received / transmitted | 152 / 193 (21.2% lost, all outside the local gateway footprint) | field |
| Endurance, parked (5 h heartbeat) | ≈286 days | model |
| Endurance, 1 h of riding per day (receiver kept warm) | ≈56 days | model |
| Brownout or watchdog resets in 12 days | 0 | field |

`results/figures/energy_parametric.png` shows the endurance as a function of the reporting
interval, the daily riding time, the spreading factor and the GNSS timeout.

## Reproducing the analysis

```bash
cd analysis
pip install -r requirements.txt
python3 energy_model.py          # prints the energy-model tables
python3 plot_field_results.py    # TTFF, RSSI and battery figures
python3 plot_energy_model.py     # four-panel parametric figure
python3 field_summary.py ../data/field_campaign_2026-06.jsonl   # text summary (Portuguese)
```

## Getting started with the hardware

1. Wire the LIS3DH to the Heltec board as described in `hardware/README.md`.
2. Register the device in a TTN application (EU868, LoRaWAN 1.0.x, OTAA) and add the decoder
   in `server/ttn/decoder.js`.
3. Copy `firmware/isel_tracker/secrets.example.h` to `secrets.h`, fill in your DevEUI,
   JoinEUI and AppKey, and flash the firmware (see `firmware/README.md`).
4. Optionally import the Node-RED nodes and the Home Assistant configuration in `server/`.

## Licence

- Firmware, server code and analysis scripts: MIT (`LICENSE`).
- Data, results, figures and hardware design files: CC BY 4.0 (`LICENSE-DATA.md`).

## Citation

If you use this work, please cite it as described in `CITATION.cff`.

## Acknowledgements

Supervision: Luís M. Pires. Laboratory facilities: Instituto Superior de Engenharia de Lisboa.
