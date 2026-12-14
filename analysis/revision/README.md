# Revised analysis (December 2026)

Run from this folder. Inputs are the files in `../../data/`; outputs go to `../../results/revision/`.

| Script | Output |
|---|---|
| `analysis.py` | `results.json`: re-analysis of the field log (14 June to 8 December 2026): fix classification, GNSS outcomes by receiver state with Wilson intervals and Kaplan–Meier estimates, trip-start latency, packet delivery, repeated uplinks, per-sub-band duty cycle, long-term operation |
| `energy_model_v2.py` | `energy_model_v2.json`: energy model with the currents measured at the battery terminals: reconstruction of the field discharges, charge of the repeated uplinks, park-and-ride phases converted to the battery side, endurance projections and airtime budget |
| `figs_data.py` | Figures 5, 6, trip-start latency and long-term operation (runs `analysis.py`) |
| `figs_revision.py` | Phase currents, park-and-ride charge and position error by GNSS regime |
| `diagrams.py` | Hardware block diagram, firmware state machine and methodology |

The extraction of `gnss_regimes_frames.csv` and `spreading_factor_frames.csv` from the raw console
exports is not included, because those exports contain coordinates.
