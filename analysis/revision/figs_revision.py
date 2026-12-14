"""Figuras da revisão (13 Dez 2026): E0a (corrente na bateria), E5 vs E6 (carga acumulada), E2 (erro por regime)."""
import csv, datetime as dt, os, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import matplotlib.figure as _mf
_sf = _mf.Figure.savefig
def _savefig(self, *a, **k):
    k.setdefault('metadata', {'Author': 'Eduardo S. Ferreira'})
    return _sf(self, *a, **k)
_mf.Figure.savefig = _savefig
HERE = os.path.dirname(os.path.abspath(__file__)); REV = os.path.normpath(os.path.join(HERE, '..'))
REPO = os.path.normpath(os.path.join(HERE, '..', '..')); X = os.path.join(REPO, 'data', 'experiments_2026-12')
OUT = os.path.join(REPO, 'results', 'revision', 'figures'); os.makedirs(OUT, exist_ok=True)
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': TXT2, 'axes.labelcolor': TXT, 'xtick.color': TXT2,
                     'ytick.color': TXT2, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'savefig.dpi': 200})

# ---------------------------------------------------------------- E0a
t, v = [], []
for l in open(os.path.join(X, 'phase_currents_battery_readings.txt')):
    if l.startswith('#') or not l.strip(): continue
    p = l.split()
    if p[1] == 'NA' or 'RESET' in l or ' T' in l: continue
    t.append(int(p[0]) / 60); v.append(float(p[1].rstrip('?')))
fig, ax = plt.subplots(figsize=(7.2, 3.0))
ax.plot(t, v, color=BLUE, lw=1.4)
ax.set_yscale('log'); ax.set_ylim(0.7, 250)
ax.set_yticks([1, 2, 5, 10, 20, 50, 100, 200]); ax.set_yticklabels(['1', '2', '5', '10', '20', '50', '100', '200'])
ax.set_xlabel('Time since start of recording (min)'); ax.set_ylabel('Battery current (mA)')
lab = [('A', 0, 34, '35.6'), ('B', 34, 54, '42.2'), ('C', 54, 64, '145.8'), ('D+D2', 64, 250, '77.6'),
       ('E', 250, 310, '41.8'), ('F', 310, 370, '1.14')]
for c0 in (0, 370):
    for n, a, b, m in lab:
        ax.axvline((c0 + a) / 60, color=GRID, lw=0.8, zorder=0)
for n, a, b, m in lab[3:]:
    ax.text((a + b) / 120, 210, n, ha='center', va='center', color=TXT2, fontsize=7.5)
ax.text(0.53, 210, 'A–C', ha='center', va='center', color=TXT2, fontsize=7.5)
fig.text(0.01, 0.015, 'Mean per phase: A MCU 35.6 · B RX 42.2 · C TX 145.8 · D+D2 GNSS acquisition 77.6 · '
         'E sleep, GNSS on 41.8 · F sleep, GNSS off 1.14 mA', color=TXT2, fontsize=7.2)
ax.text(810 / 60, 210, 'cycle 3 (partial)', color=TXT2, fontsize=7.5, ha='center')
ax.axvspan(866 / 60, 872 / 60, color='#efefef', zorder=0)
ax.set_title('Complete-device current at the battery terminals (4.07 V), repeated phase cycles', loc='left', fontsize=9.5, color=TXT)
fig.tight_layout(rect=(0, 0.05, 1, 1)); fig.savefig(os.path.join(OUT, 'fig_E0a_corrente_bateria.png')); plt.close(fig)

# ---------------------------------------------------------------- E5 vs E6
def fac(i):
    if i < 5: return 0.68
    if i < 30: return 0.68 + (i - 5) / 25 * 0.32
    if i < 44: return 1.0
    if i < 60: return 0.885
    if i < 110: return 0.965
    return 1.11
def cum(path, start):
    t0 = dt.datetime(2026, 12, 13, *start, tzinfo=dt.timezone.utc).timestamp()
    rows = list(csv.DictReader(open(path)))
    X, Y, q, prev = [], [], 0.0, None
    for r in rows:
        tt = float(r['epoch'])
        if tt < t0 or tt > t0 + 75 * 60: prev = tt; continue
        i = float(r['current_A']) * 1000
        if prev is not None and prev >= t0: q += i * fac(i) * (tt - prev) / 3600
        prev = tt; X.append((tt - t0) / 60); Y.append(q)
    return X, Y
x5, y5 = cum(os.path.join(X, 'park_ride_continuous_tracking_usb_meter.csv'), (15, 47))
x6, y6 = cum(os.path.join(X, 'park_ride_power_cycling_usb_meter.csv'), (17, 17))
fig, ax = plt.subplots(figsize=(7.2, 3.0))
ax.plot(x5, y5, color=BLUE, lw=2); ax.plot(x6, y6, color=ORANGE, lw=2)
ax.text(x5[-1] + 0.8, y5[-1], f'GNSS kept powered\nwhile riding\n{y5[-1]:.1f} mAh', color=TXT, va='center', fontsize=8)
ax.text(x6[-1] + 0.8, y6[-1], f'GNSS powered down\nbetween reports\n{y6[-1]:.1f} mAh', color=TXT, va='center', fontsize=8)
for xv in (20, 55): ax.axvline(xv, color=TXT2, lw=0.8, ls=(0, (3, 3)))
for xa, ya, s in ((10, 14, 'parked'), (37.5, 26.5, 'riding (device moved every minute)'), (65, 14, 'parked')):
    ax.text(xa, ya, s, ha='center', va='center', color=TXT2, fontsize=7.5)
ax.set_xlim(0, 100); ax.set_xticks(range(0, 80, 10))
ax.set_xlabel('Time since start of cycle (min)'); ax.set_ylabel('Cumulative charge (mAh, battery side)')
ax.set_title('Same park–ride–park cycle with two GNSS strategies', loc='left', fontsize=9.5, color=TXT)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig_E5_E6_carga.png')); plt.close(fig)

# ---------------------------------------------------------------- E2
G = {0: [], 1: [], 2: []}
for r in csv.DictReader(open(os.path.join(X, 'gnss_regimes_frames.csv'))):
    if r['outcome'] == 'fix' and r['err_L_m']: G[int(r['regime'])].append(float(r['err_L_m']))
names = {0: 'Kept powered', 1: 'Off for 30 s', 2: 'Off for 10 min'}
fig, ax = plt.subplots(figsize=(7.2, 2.6))
import random; random.seed(3)
for k, c in zip((0, 1, 2), (BLUE, ORANGE, AQUA)):
    ys = [2 - k + random.uniform(-0.18, 0.18) for _ in G[k]]
    ax.scatter(G[k], ys, s=26, color=c, edgecolor='white', linewidth=0.8, zorder=3)
    m = sorted(G[k])[len(G[k]) // 2] if len(G[k]) % 2 else sum(sorted(G[k])[len(G[k]) // 2 - 1:len(G[k]) // 2 + 1]) / 2
    ax.plot([m, m], [2 - k - 0.3, 2 - k + 0.3], color=TXT, lw=1.5, zorder=4)
ax.axvline(25, color=TXT2, lw=0.9, ls=(0, (3, 3))); ax.text(26, 2.45, '25 m', color=TXT2, fontsize=7.5)
ax.set_yticks([2, 1, 0]); ax.set_yticklabels([f'{names[k]} (n={len(G[k])})' for k in (0, 1, 2)])
ax.set_xscale('log'); ax.set_xlim(1, 300); ax.set_xticks([1, 2, 5, 10, 25, 50, 100, 200]); ax.set_xticklabels(['1', '2', '5', '10', '25', '50', '100', '200'])
ax.set_ylim(-0.6, 2.6); ax.grid(axis='y', visible=False)
ax.set_xlabel('Horizontal error from the reference point (m, log scale); bar = median')
fig.tight_layout(rect=(0, 0, 1, 0.9))
fig.text(0.01, 0.95, 'Position error by GNSS power regime before the fix (static, open sky)', fontsize=9.5, color=TXT, va='center'); fig.savefig(os.path.join(OUT, 'fig_E2_erro_regime.png')); plt.close(fig)
print('ok', {k: len(v) for k, v in G.items()})
