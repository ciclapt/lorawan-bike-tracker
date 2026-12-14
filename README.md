# LoRaWAN Bike Tracker

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25195734.svg)](https://doi.org/10.5281/zenodo.25195734)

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
| `firmware/` | Arduino firmware v1.1-OPT used in the field and test firmware v1.2 used in the controlled experiments (see `firmware/README.md`) |
| `server/ttn/` | Payload decoders for the TTN application server (`decoder.js` for v1.1-OPT, `decoder_v1.6.js` for v1.2) |
| `server/node-red/` | Node-RED function nodes: payload extraction, MQTT Discovery, JSON Lines logger, battery-life flow |
| `server/home-assistant/` | Lovelace dashboard, map selector and notification automation |
| `hardware/` | Wiring of the accelerometer, bill of materials and the parametric 3D enclosure (OpenSCAD + STL) |
| `data/` | Field-campaign telemetry (June 2026), the complete anonymised field log (14 June to 11 December 2026) and the controlled experiments of December 2026 (see `data/README.md`) |
| `analysis/` | Scripts of the original submission and, in `analysis/revision/`, the scripts of the revised analysis |
| `results/` | Generated figures and summaries; `results/revision/` holds the revised results |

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

## Key results (revised analysis, December 2026)

| Quantity | Value | Origin |
|---|---|---|
| Quiescent current of the complete device, at the battery terminals | 0.6 mA (before the first trip of a session) to 1.14 mA | measured |
| Current at the battery terminals: GNSS acquisition / receiver kept powered in deep sleep / TX at 14 dBm | 77.6 / 41.8 / 145.8 mA | measured |
| GNSS success with the receiver kept powered / previously off | 76.8% (43/56) / 58.6% (34/58) | field campaign |
| Median TTFF of successful fixes, receiver kept powered / previously off | 1 s / 43.5 s | field campaign |
| Uplinks received / transmitted | 152 / 193 (PDR 78.8%) | field campaign |
| Charge during a 35 min ride, receiver kept powered / powered down between reports | 24.4 / 3.3 mAh | controlled experiment |
| Endurance, parked | 56 to 99 days | model with measured currents |
| Endurance, 1 h of riding per day, receiver kept powered / powered down between reports | 22 to 26 / 46 to 69 days | model with measured currents |

The values of the original submission (0.15 mA quiescent current and 286 days parked) were based on
bench currents of the board alone and are superseded by the table above. The first release
(v1.1) also labelled as "cached" the positions reported with a TTFF of 0 s; they are fresh fixes
obtained in less than 0.5 s, and no cached position was transmitted.

## Reproducing the analysis

Revised analysis (December 2026), from the files in `data/`:

```bash
cd analysis/revision
pip install -r ../requirements.txt
python3 analysis.py          # results/revision/results.json (field log re-analysis)
python3 energy_model_v2.py   # results/revision/energy_model_v2.json
python3 figs_data.py         # field figures in results/revision/figures/
python3 figs_revision.py     # experiment figures
python3 diagrams.py          # hardware, state machine and methodology diagrams
```

Original submission:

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

## Authors

Eduardo S. Ferreira and Luís M. Pires, Instituto Superior de Engenharia de Lisboa (ISEL).

## Licence

- Firmware, server code and analysis scripts: MIT (`LICENSE`).
- Data, results, figures and hardware design files: CC BY 4.0 (`LICENSE-DATA.md`).

## Citation

If you use this work, please cite it as described in `CITATION.cff`. Archived release v1.2: DOI 10.5281/zenodo.25195734 (all versions: 10.5281/zenodo.25195733).

## Acknowledgements

Laboratory facilities: Instituto Superior de Engenharia de Lisboa.
