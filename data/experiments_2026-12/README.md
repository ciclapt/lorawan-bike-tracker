# Controlled experiments, 12 and 13 December 2026

Firmware v1.2-TEST (see `firmware/README.md` for the configuration of each experiment). Times are
UTC. Coordinates were removed; positioning errors are given relative to the reference.

| File | Experiment | Contents |
|---|---|---|
| `phase_currents_battery_readings.txt` | Phase currents at the battery terminals | multimeter (Kuman WH5000A, fixed mA range) in series with the cell (4.07 V), display recorded and read every 2 s |
| `phase_currents_battery_phase_means.txt` | idem | mean current per phase and cycle: A MCU active, B LoRa RX, C LoRa TX at 14 dBm, D+D2 GNSS acquisition, E deep sleep with the GNSS powered, F deep sleep with Vext cut |
| `phase_currents_usb_meter.csv` | Same phase sequence at the USB input | USB power meter (FNIRSI FNB58), one sample every 0.25 s |
| `park_ride_continuous_tracking_usb_meter.csv` | Park-and-ride cycle (20 min parked, 35 min riding, 20 min parked), receiver kept powered while riding | USB power meter, battery disconnected; during the riding phase the device was moved by hand for a few seconds every minute |
| `park_ride_power_cycling_usb_meter.csv` | Same cycle, receiver powered down between reports | idem |
| `gnss_regimes_frames.csv` | GNSS acquisition by power regime, static, open sky | one row per attempt: regime (0 kept powered, 1 off 30 s, 2 off 10 min), outcome, TTFF, Vext-to-first-byte, Vext-to-NMEA, HDOP, satellites, error relative to the reference point (`err_L_m`, `dE_m`, `dN_m`; reference coordinates from satellite imagery, not published) and receiving gateways |
| `spreading_factor_frames.csv` | SF7/SF10/SF12 alternated on consecutive frames, fixed location | airtime, cumulative airtime reported by the firmware, receiving gateways, RSSI and SNR at the local gateway |
| `trip_start_paired_trials.csv` | Paired alert-first and GNSS-first trip starts | time from the physical motion onset (1 Hz phone track, first sample with a sustained speed ≥ 0.5 m/s) to the first notification and to the first position |
| `positioning_accuracy_summary.csv` | Positioning accuracy | summary per condition (static by regime, two routes); per-fix errors on the routes are not published because they require the coordinates |
| `devstatusreq_downlink_event.json`, `devstatusans_uplink_event.json` | Repeated-uplink mechanism (field firmware v1.1-OPT) | network-server events: MAC-only downlink with DevStatusReq (FOpts 06) and the following uplink in the same wake-up carrying DevStatusAns (FOpts 06 00 08) |
| `test_firmware_v1.2_frames.jsonl` | All sessions with v1.2-TEST | uplinks logged by Node-RED, anonymised as the field log |

The USB-side charge of the park-and-ride cycles is converted to the battery side in
`analysis/revision/energy_model_v2.py` with the per-state ratios measured on both sides.
