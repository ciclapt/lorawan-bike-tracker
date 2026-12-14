# Changelog

## v1.2 (December 2026): revision release

Added for the revision of the paper (MDPI Designs, manuscript designs-4762207).

Firmware v1.2-TEST (`firmware/isel_tracker_v1.2_test/`), changes from v1.1-OPT:

- Immediate motion alert: optional 12-byte frame (header 0xA2) sent before the GNSS acquisition
  at trip start (`TEST_ALERT_FIRST`; value 2 alternates alert-first and GNSS-first).
- Repeated uplinks suppressed: an uplink scheduled by the MAC layer (sticky answer to the
  network-server DevStatusReq, about once per day) no longer re-runs the SEND state with a new
  GNSS attempt and frame; such events are counted.
- Daily airtime budget (TTN fair-use policy): 30 s per 24 h with a 6 s reserve for heartbeats and
  trip-start alerts; above 80% of the 24 s motion share the reporting interval is doubled, and no
  uplink is sent if it would exceed 30 s.
- Extra diagnostics appended to 0xA0/0xA1 (8 bytes): accepted and rejected motion wake-ups,
  suppressed MAC repeats, age of the reported position and flags (receiver powered before the
  attempt, trip start).
- Test modes: per-attempt GNSS record (0xA6: power state, Vext-on instant, first UART byte, first
  NMEA sentence, fix or timeout), SF7/SF10/SF12 frames with cumulative airtime (0xA7), phase
  sequence for current measurements, motion-detection summary (0xA4).
- Decoder `server/ttn/decoder_v1.6.js` for the new fields.

Data and analysis:

- `data/field_log_2026-06-14_to_2026-12-11.jsonl`: complete anonymised Node-RED log of the field
  firmware (616 uplinks).
- `data/experiments_2026-12/`: data of the controlled experiments of 12 and 13 December 2026.
- `analysis/revision/` and `results/revision/`: revised analysis, energy model with currents
  measured at the battery terminals, and figures.
- Correction: positions reported with TTFF = 0 s were labelled as cached in v1.1; they are fresh
  fixes obtained in less than 0.5 s by a receiver kept powered.

## v1.1 (July 2026): initial public release

Firmware v1.1-OPT, field-campaign data (June 2026), enclosure, back-end configuration and analysis.
