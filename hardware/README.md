# Hardware

## Components

| Component | Reference | Approx. cost (2026) |
|---|---|---|
| Development board | Heltec Wireless Tracker V1.1 (ESP32-S3, SX1262, UC6580, antennas) | 30–40 € |
| Accelerometer | LIS3DH breakout (GY-LIS3DH) | 3–6 € |
| Battery | Li-Po 2000 mAh, 3.7 V, with protection circuit | 8–12 € |
| Enclosure | 3D-printed PLA/PETG, about 60–80 g | 1–3 € |
| Fasteners and wiring | M3/M4 screws and nuts, wires, switch | 2–4 € |
| **Total** | | **≈45–65 €** |

Note: the status LED of the LIS3DH breakout draws about 0.13 mA permanently, which is most
of the standby consumption. Removing it, or using a custom board, roughly doubles the
endurance of a parked device.

## Wiring of the LIS3DH

| LIS3DH | Heltec Wireless Tracker | Function |
|---|---|---|
| VIN | 3V3 | supply |
| GND | GND | ground |
| SCL | GPIO5 | I²C clock |
| SDA | GPIO4 | I²C data |
| INT (INT1) | GPIO6 | wake-on-motion (ext1), latched, active low |
| CS | 3V3 | selects I²C mode |
| SDO | GND | I²C address LSB |

The SX1262 (SPI) and the UC6580 (UART, 115 200 bps) are connected on the board. The battery
voltage is read on GPIO1 through a divider enabled by GPIO2 only during the measurement.

## Enclosure

`enclosure/tracker_case.scad` is the parametric OpenSCAD model (comments in Portuguese):
a box for the board and the cell, a sliding lid locked by one M3 screw, a reflector face that
makes the device look like an ordinary bicycle reflector, and two half-clamps that bolt it to
a tube of the frame or rear rack.

`enclosure/stl/` contains the exported parts used in the prototype: `box.stl`, `lid.stl`,
`clamp_upper.stl` and `clamp_lower.stl`. To regenerate them, run `bash export_parts.sh` in
`enclosure/` with OpenSCAD installed (the script writes the parts with their Portuguese names:
caixa, tampa, bracadeira_superior, bracadeira_inferior).
