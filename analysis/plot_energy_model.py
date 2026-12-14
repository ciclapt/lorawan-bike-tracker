# Author: Eduardo S. Ferreira (ISEL), 2026
"""Parametric analysis of the energy model (reporting interval, riding time, SF, GNSS timeout)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import os
import energy_model as E
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'results', 'figures')
os.makedirs(OUT, exist_ok=True)

BLUE = '#1F6FB4'; ORANGE = '#D9770F'; INK = '#222222'; MUTED = '#6B6B6B'; GRID = '#DDDDDD'
SFC = ['#9CC3E6', '#1F6FB4', '#0D3A63']
plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['TeX Gyre Pagella', 'Palatino Linotype', 'DejaVu Serif'],
    'font.size': 7, 'axes.labelsize': 7, 'legend.fontsize': 6.4, 'xtick.labelsize': 6.5,
    'ytick.labelsize': 6.5, 'axes.edgecolor': '#888888', 'axes.linewidth': 0.6,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.labelcolor': INK, 'text.color': INK,
    'savefig.dpi': 400, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.03})
CM = 1 / 2.54


def clean(ax, ygrid=True):
    if ygrid:
        ax.yaxis.grid(True, color=GRID, linewidth=0.5, zorder=0)
    ax.set_axisbelow(True)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)


def target(ax, x0, x1):
    ax.axhline(60, color=MUTED, ls='--', lw=0.7, zorder=2)


def tag(ax, t):
    ax.text(-0.02, 1.04, t, transform=ax.transAxes, fontweight='bold', fontsize=8, ha='right', va='bottom')


fig, axs = plt.subplots(2, 2, figsize=(13.6 * CM, 10.8 * CM))
plt.subplots_adjust(wspace=0.38, hspace=0.75)

# (a) reporting interval, parked
ax = axs[0, 0]
mins = np.logspace(np.log10(5), np.log10(1440), 200)
d = [E.days(E.daily(hb_h=m / 60)) for m in mins]
ax.plot(mins, d, color=BLUE, lw=1.3, zorder=3)
ax.set_xscale('log'); ax.set_xticks([5, 15, 30, 60, 120, 300, 720, 1440])
ax.set_xticklabels(['5 min', '15', '30', '1 h', '2', '5', '12', '24 h'])
target(ax, 5, 1440)
ax.text(1300, 38, '60-day target', fontsize=6.2, color=MUTED, ha='right')
m60 = next(m for m in mins if E.days(E.daily(hb_h=m / 60)) >= 60)
ax.plot([m60], [60], 'o', ms=3.2, color=ORANGE, zorder=4)
ax.annotate(f'≈{m60:.0f} min', xy=(m60, 60), xytext=(6.5, 150), fontsize=6.2,
            arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
d5 = E.days(E.daily())
ax.plot([300], [d5], 'o', ms=3.2, color=BLUE, zorder=4)
ax.annotate(f'5 h heartbeat: {d5:.0f} days', xy=(300, d5), xytext=(7, 330), fontsize=6.2,
            arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
ax.set_xlabel('Reporting interval (parked, one cold acquisition per report)')
ax.set_ylabel('Endurance (days)'); ax.set_ylim(0, 420); clean(ax); tag(ax, '(a)')

# (b) daily riding time
ax = axs[0, 1]
hrs = np.linspace(0, 6, 121)
ax.plot(hrs, [E.days(E.daily(ride_h=h, variant='percycle')) for h in hrs], color=BLUE, lw=1.3,
        label='Per-cycle acquisition', zorder=3)
ax.plot(hrs, [E.days(E.daily(ride_h=h)) for h in hrs], color=ORANGE, lw=1.3,
        label='Warm receiver (implemented)', zorder=3)
target(ax, 0, 6)
ax.text(6, 64, '60 days', fontsize=6.2, color=MUTED, ha='right', va='bottom')
ax.set_xlabel('Daily riding time (h)'); ax.set_ylabel('Endurance (days)')
ax.set_ylim(0, 320); ax.set_xlim(0, 6); clean(ax)
ax.legend(frameon=False, loc='upper right', bbox_to_anchor=(1.0, 0.86), handlelength=1.6); tag(ax, '(b)')

# (c) spreading factor
ax = axs[1, 0]
profiles = [0, 0.5, 1, 2, 4]
labels = ['Parked', '0.5 h', '1 h', '2 h', '4 h']
x = np.arange(len(profiles)); w = 0.26
for k, sf in enumerate((7, 10, 12)):
    vals = [E.days(E.daily(ride_h=h, sf=sf)) for h in profiles]
    ax.bar(x + (k - 1) * w, vals, w * 0.92, color=SFC[k], label=f'SF{sf}', zorder=3)
loss0 = 100 * (1 - E.days(E.daily(sf=12)) / E.days(E.daily(sf=7)))
ax.annotate(f'SF7→SF12: −{loss0:.1f}%', xy=(0.3, E.days(E.daily(sf=12))), xytext=(1.0, 200), fontsize=6.2, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
ax.set_xticks(x); ax.set_xticklabels(labels)
ax.set_ylabel('Endurance (days)'); ax.set_ylim(0, 360); clean(ax)
ax.legend(frameon=False, loc='upper right', ncol=3, handlelength=1.0, columnspacing=0.8)
ax.set_xlabel('Daily riding time (receiver kept warm while riding)'); tag(ax, '(c)')

# (d) GNSS timeout
ax = axs[1, 1]
fx, fl = E.timer_ttffs()
Ts = np.arange(15, 121, 1)
ref5 = E.days(E.daily(t_acq=E.timeout_curve(100, fx, fl)[0]))
ref30 = E.days(E.daily(hb_h=0.5, t_acq=E.timeout_curve(100, fx, fl)[0]))
r5 = [E.days(E.daily(t_acq=E.timeout_curve(T, fx, fl)[0])) / ref5 for T in Ts]
r30 = [E.days(E.daily(hb_h=0.5, t_acq=E.timeout_curve(T, fx, fl)[0])) / ref30 for T in Ts]
pf = [E.timeout_curve(T, fx, fl)[1] for T in Ts]
ax.plot(Ts, r5, color=BLUE, lw=1.3, label='Endurance, 5 h heartbeat', zorder=3)
ax.plot(Ts, r30, color=BLUE, lw=1.3, ls=(0, (4, 1.5)), label='Endurance, 30 min reports', zorder=3)
ax.axvline(100, color=MUTED, lw=0.6, ls=':', zorder=2)
ax.text(98.5, 1.15, 'firmware timeout', fontsize=6.0, color=MUTED, rotation=90, va='bottom', ha='right')
ax.set_xlabel('GNSS acquisition timeout (s)')
ax.set_ylabel('Endurance relative to 100 s', color=BLUE)
ax.set_ylim(0.8, 2.8); clean(ax)
ax2 = ax.twinx()
ax2.step(Ts, pf, where='post', color=ORANGE, lw=1.2, label='Fix probability (right axis)', zorder=3)
ax2.set_ylim(0, 1.0); ax2.set_ylabel('Fix probability', color=ORANGE)
ax2.spines['top'].set_visible(False); ax2.spines['right'].set_color('#888888')
h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1 + l2, frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.27), ncol=2, handlelength=1.8, columnspacing=1.0)
tag(ax, '(d)')

fig.savefig(os.path.join(OUT, 'energy_parametric.png'))
print('param ok; 60-day interval', m60, 'ratio15 5h', r5[0], '30min', r30[0], 'r90', r5[75], r30[75])
