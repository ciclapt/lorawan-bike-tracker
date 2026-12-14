"""Revised diagrams: hardware block diagram (Fig. 2), firmware state machine (Fig. 4), methodology flowchart."""
import matplotlib, os
os.makedirs('../../results/revision/figures', exist_ok=True)
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import matplotlib.figure as _mf
_sf = _mf.Figure.savefig
def _savefig(self, *a, **k):
    k.setdefault('metadata', {'Author': 'Eduardo S. Ferreira'})
    return _sf(self, *a, **k)
_mf.Figure.savefig = _savefig
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Polygon
CM = 1 / 2.54
INK = '#1a1a1a'; MUTED = '#6B6B6B'
BLUE = '#1F6FB4'; BLUE_F = '#EAF1FA'; GREEN = '#4F9D4F'; GREEN_F = '#E9F3E9'
ORANGE = '#D9770F'; ORANGE_F = '#FBEDE3'; GREY = '#777777'; GREY_F = '#EFEFEF'
GOLD = '#D9A21B'; GOLD_F = '#FDF3DE'; TEAL = '#2E8B8B'; TEAL_F = '#E6F4F4'
plt.rcParams.update({'font.family': 'serif',
                     'font.serif': ['TeX Gyre Pagella', 'Palatino Linotype', 'DejaVu Serif'], 'font.size': 7})

def box(ax, x, y, w, h, text, fc, ec, fs=6.4, lw=0.9, rs=1.0, bold=False, ls='-'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f'round,pad=0,rounding_size={rs}', fc=fc, ec=ec, lw=lw,
                                zorder=2, linestyle=ls))
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs, color=INK, zorder=3,
            linespacing=1.3, fontweight='bold' if bold else 'normal')

def diamond(ax, cx, cy, w, h, text, fs=6.3):
    ax.add_patch(Polygon([[cx, cy + h / 2], [cx + w / 2, cy], [cx, cy - h / 2], [cx - w / 2, cy]], closed=True,
                         fc=GOLD_F, ec=GOLD, lw=0.9, zorder=2))
    ax.text(cx, cy, text, ha='center', va='center', fontsize=fs, color=INK, zorder=3, linespacing=1.2)

def line(ax, xs, ys, color=INK, ls='-', lw=0.8):
    ax.plot(xs, ys, color=color, ls=ls, lw=lw, zorder=1, solid_capstyle='butt')

def arrow(ax, p0, p1, color=INK, ls='-', lw=0.8, both=False):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle='<|-|>' if both else '-|>', mutation_scale=7, lw=lw,
                                 color=color, linestyle=ls, shrinkA=0, shrinkB=0, zorder=1))

def lab(ax, x, y, t, ha='center', va='bottom', fs=6.0, color=MUTED, **kw):
    ax.text(x, y, t, ha=ha, va=va, fontsize=fs, color=color, style='italic', zorder=4, **kw)

# ============================================================ hardware block diagram (corrected)
fig, ax = plt.subplots(figsize=(13.6 * CM, 9.0 * CM))
ax.set_xlim(0, 100); ax.set_ylim(2, 72); ax.axis('off')
F = 6.2
ax.add_patch(FancyBboxPatch((8.5, 19.5), 90.5, 51.5, boxstyle='round,pad=0,rounding_size=1.5', fc='none', ec=GREY,
                            lw=0.7, ls=(0, (4, 2)), zorder=0))
lab(ax, 53.5, 68.6, 'Heltec Wireless Tracker V1.1 board', fs=6.0, va='center')
box(ax, 40, 26, 18, 37, 'ESP32-S3FN8\nXtensa LX7\n240 MHz\n8 MB flash\n512 KB SRAM\n\nRTC memory:\nsession, position,\ncounters', BLUE_F, BLUE, fs=F)
box(ax, 11, 52, 23, 10, 'SX1262 LoRa\n868 MHz, 14 dBm\nSF10, BW 125 kHz', 'white', BLUE, fs=F)
box(ax, 11, 36, 23, 10, 'UC6580 GNSS\nGPS, GLONASS,\nBeiDou, Galileo (L1)', 'white', GREEN, fs=F)
box(ax, 0, 53, 7, 8, 'LoRa\nant.', GREY_F, GREY, fs=5.8)
box(ax, 0, 37, 7, 8, 'GNSS\nant.', GREY_F, GREY, fs=5.8)
arrow(ax, (7, 57), (11, 57), both=True); arrow(ax, (7, 41), (11, 41))
arrow(ax, (34, 57), (40, 57), both=True); lab(ax, 37, 57.7, 'SPI', fs=5.9)
arrow(ax, (34, 41), (40, 41), both=True); lab(ax, 37, 41.7, 'UART', fs=5.9)
# power path
box(ax, 70, 62, 28, 5.5, 'USB-C (charging)', GREY_F, GREY, fs=F)
box(ax, 70, 52, 28, 6, 'TP4054 linear charger', GOLD_F, GOLD, fs=F)
box(ax, 70, 42, 28, 6, 'Li-Po cell, 3.7 V, 2000 mAh', GOLD_F, GOLD, fs=F)
box(ax, 69.5, 25, 13, 9, 'CE6260B33M\nLDO, 3.3 V\nVDD_3V3', ORANGE_F, ORANGE, fs=5.9)
box(ax, 85.5, 25, 13, 9, 'CE6260B33M\nLDO, 3.3 V\nVext', GREEN_F, GREEN, fs=5.9)
arrow(ax, (84, 62), (84, 58)); arrow(ax, (84, 52), (84, 48))
line(ax, [84, 84], [42, 39.6])
ax.add_patch(plt.Circle((84, 38.2), 1.4, fc='white', ec=INK, lw=0.7, zorder=3))
ax.text(84, 38.2, 'A', ha='center', va='center', fontsize=5.6, zorder=4)
ax.text(82, 38.4, 'meter in series\nwith the cell', fontsize=5.2, color=MUTED, style='italic', va='center', ha='right', zorder=4, linespacing=1.1)
line(ax, [84, 84], [36.8, 36]); line(ax, [76, 92], [36, 36])
arrow(ax, (76, 36), (76, 34)); arrow(ax, (92, 36), (92, 34))
arrow(ax, (69, 29.5), (58, 29.5)); lab(ax, 63.5, 30.2, 'VDD_3V3', fs=5.5)
line(ax, [70, 58], [45, 45], MUTED, (0, (2, 1.5)), 0.6)
lab(ax, 64, 45.6, 'V_bat', fs=5.4)
# switched GNSS rail
line(ax, [92, 92], [25, 22.5], GREEN, '-', 0.8); line(ax, [92, 22.5], [22.5, 22.5], GREEN, '-', 0.8)
arrow(ax, (22.5, 22.5), (22.5, 36), GREEN)
ax.text(74, 21.6, 'Vext (GPIO3): cut in deep sleep, held on while moving', fontsize=5.4, color=GREEN,
        style='italic', ha='center', va='top', zorder=4)
# external accelerometer
box(ax, 4, 4, 27, 13, 'LIS3DH breakout (external)\n50 Hz low power, ±2 g\nINT1: 128 mg for 100 ms\nstatus LED ≈ 0.13 mA', 'white', ORANGE, fs=F)
line(ax, [31, 45], [12.5, 12.5]); arrow(ax, (45, 12.5), (45, 26), both=False)
arrow(ax, (31, 12.5), (31.01, 12.5), both=True)
lab(ax, 38, 13.2, 'I²C (GPIO4/5)', fs=5.6)
line(ax, [31, 52], [7, 7], ORANGE); arrow(ax, (52, 7), (52, 26), ORANGE)
lab(ax, 53.2, 7.0, 'INT1 → GPIO6 (ext1 wake-up)', fs=5.6, color=ORANGE, ha='left', va='center')
fig.savefig('../../results/revision/figures/fig2_hw_corrected.png', dpi=600, bbox_inches='tight', pad_inches=0.03)
plt.close(fig)

# ============================================================ firmware state machine (revised)
fig, ax = plt.subplots(figsize=(13.6 * CM, 8.6 * CM))
ax.set_xlim(0, 100); ax.set_ylim(2, 64); ax.axis('off')
# row 1
box(ax, 0, 49, 14, 10, 'Reset and\ninitialization\n(OTAA join)', GREY_F, GREY)
box(ax, 18, 48, 22, 12, 'Deep sleep A\nGNSS off, IMU armed\ntimer: 5, 12 or 24 h', BLUE_F, BLUE)
diamond(ax, 52, 54, 17, 11, 'Wake-up\nsource?')
box(ax, 70, 48, 22, 12, 'Motion check\nFIFO: ≤ 32 samples\n(640 ms at 50 Hz)', ORANGE_F, ORANGE)
arrow(ax, (14, 54), (18, 54)); arrow(ax, (40, 54), (43.5, 54)); arrow(ax, (60.5, 54), (70, 54)); lab(ax, 65, 54.6, 'INT1')
line(ax, [92, 95], [54, 54], MUTED, (0, (3, 2))); line(ax, [95, 95], [54, 62.5], MUTED, (0, (3, 2)))
line(ax, [95, 29], [62.5, 62.5], MUTED, (0, (3, 2))); arrow(ax, (29, 62.5), (29, 60), MUTED, (0, (3, 2)))
lab(ax, 62, 63.0, 'not confirmed (false positive): back to sleep')
# row 2
diamond(ax, 81, 37, 22, 11, 'Last TX\n< 420 s ago?')
arrow(ax, (81, 48), (81, 42.5)); lab(ax, 82, 45.3, 'confirmed', ha='left', va='center')
box(ax, 42, 30.5, 21, 13, 'Deep sleep B\n(debounce, ≤ 420 s)\nGNSS kept powered,\nIMU disarmed', GREEN_F, GREEN, fs=6.0)
arrow(ax, (70, 37), (63, 37)); lab(ax, 68.4, 37.6, 'yes')
diamond(ax, 23.5, 37, 27, 14, 'Motion\nlatched during\nthe debounce?', fs=5.9)
arrow(ax, (42, 37), (37, 37)); lab(ax, 39.5, 37.6, 'timer', ha='center', fs=5.4)
arrow(ax, (23.5, 44), (23.5, 48)); lab(ax, 24.3, 46.0, 'no: trip ended, GNSS off', ha='left', va='center')
# row 3
box(ax, 61, 3, 38, 15, 'Position\ntimer wake-up: cached fix only if still current;\notherwise GNSS acquisition, timeout 100 s,\nearly abort at 30 s on timer wake-ups\nwith no satellite ≥ 20 dB-Hz', GREEN_F, GREEN, fs=5.5)
box(ax, 28, 4, 30, 13, 'Transmission\n0xA1 (position) or 0xA0 (status)\nLoRaWAN SF10, RX1/RX2,\nwait until the MAC is idle', BLUE_F, BLUE, fs=5.9)
arrow(ax, (61, 10.5), (58, 10.5))
arrow(ax, (81, 31.5), (81, 18)); lab(ax, 82, 25, 'no', ha='left', va='center')
# timer branch and motion-latched branch to position
line(ax, [52, 52], [48.5, 46]); line(ax, [52, 66], [46, 46]); line(ax, [66, 66], [46, 21.5]); lab(ax, 53, 46.6, 'timer', ha='left')
line(ax, [23.5, 23.5], [30, 21.5]); line(ax, [23.5, 72], [21.5, 21.5]); arrow(ax, (72, 21.5), (72, 18))
lab(ax, 24.3, 26, 'yes: trip continues', ha='left', va='center')
# return to sleep A
line(ax, [28, 5], [10.5, 10.5]); line(ax, [5, 5], [10.5, 46]); line(ax, [5, 19.5], [46, 46]); arrow(ax, (19.5, 46), (19.5, 48))
lab(ax, 5.8, 19.3, 'sleep for the remaining heartbeat', ha='left', va='center', fs=5.6)
fig.savefig('../../results/revision/figures/fig4_fsm_revised.png', dpi=600, bbox_inches='tight', pad_inches=0.03)
plt.close(fig)

# ============================================================ methodology flowchart
fig, ax = plt.subplots(figsize=(13.6 * CM, 6.2 * CM))
ax.set_xlim(0, 100); ax.set_ylim(0, 44); ax.axis('off')
row1 = [(0, 'Requirements\nsix requirements\n(Section 3.1)', GREY_F, GREY),
        (20.5, 'Design\nhardware, firmware,\nLoRaWAN,\nback end', BLUE_F, BLUE),
        (41, 'Bench\ncharacterization\ncurrents,\n3 sessions', ORANGE_F, ORANGE),
        (61.5, 'Energy model\nEquations (1)–(5),\nparametric\nanalysis', TEAL_F, TEAL),
        (82, 'Field campaign\n12 days,\n152 uplinks,\non a bicycle', GREEN_F, GREEN)]
for x, t, fc, ec in row1:
    box(ax, x, 25, 18, 15, t, fc, ec, fs=5.7)
for x in (18, 38.5, 59, 79.5):
    arrow(ax, (x, 32.5), (x + 2.5, 32.5))
row2 = [(82, 'Long-term\noperation\n76 days, 602 uplinks\n(bicycle and desk)', GREEN_F, GREEN),
        (61.5, 'Analysis\nGNSS outcomes,\nlatency, delivery,\nenergy', BLUE_F, BLUE),
        (41, 'Controlled tests\ncurrents, alert,\nGNSS, accuracy,\ncharge, SF', ORANGE_F, ORANGE),
        (20.5, 'Verification\nrequirements\nagainst evidence\n(Table 14)', GREY_F, GREY)]
for x, t, fc, ec in row2:
    box(ax, x, 3, 18, 15, t, fc, ec, fs=5.7)
arrow(ax, (91, 25), (91, 18))
arrow(ax, (82, 10.5), (79.5, 10.5)); arrow(ax, (61.5, 10.5), (59, 10.5)); arrow(ax, (41, 10.5), (38.5, 10.5))
line(ax, [70.5, 70.5], [25, 21], MUTED, (0, (3, 2))); arrow(ax, (70.5, 21), (70.5, 18), MUTED, (0, (3, 2)))
lab(ax, 69.8, 21.5, 'model fed with\nlogged events', ha='right', va='center', fs=5.4)
fig.savefig('../../results/revision/figures/fig_methodology.png', dpi=600, bbox_inches='tight', pad_inches=0.03)
plt.close(fig)
print('diagrams ok')
