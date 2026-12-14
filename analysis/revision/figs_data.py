"""Data figures for the revision: TTFF/acquisition outcomes, trip-start latency, RSSI, long-term operation."""
import json, datetime as dt, collections
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import matplotlib.figure as _mf
_sf = _mf.Figure.savefig
def _savefig(self, *a, **k):
    k.setdefault('metadata', {'Author': 'Eduardo S. Ferreira'})
    return _sf(self, *a, **k)
_mf.Figure.savefig = _savefig
import matplotlib.dates as mdates
import numpy as np

BLUE = '#1F6FB4'; ORANGE = '#D9770F'; INK = '#222222'; MUTED = '#6B6B6B'; GRID = '#DDDDDD'; GREY = '#9A9A9A'
plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['TeX Gyre Pagella', 'Palatino Linotype', 'DejaVu Serif'],
    'font.size': 7.5, 'axes.labelsize': 7.5, 'legend.fontsize': 6.8, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'axes.edgecolor': '#888888', 'axes.linewidth': 0.6, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.labelcolor': INK, 'text.color': INK, 'savefig.dpi': 600, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.03})
CM = 1 / 2.54
OUT = '../../results/revision/figures/'
import os; os.makedirs(OUT, exist_ok=True)

def clean(ax):
    ax.yaxis.grid(True, color=GRID, linewidth=0.5, zorder=0); ax.set_axisbelow(True)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)

def tag(ax, t):
    ax.text(-0.02, 1.03, t, transform=ax.transAxes, fontweight='bold', fontsize=8.5, ha='right', va='bottom')

import analysis as _A
res = json.load(open('../../results/revision/results.json'))
R = [json.loads(l) for l in open('../../data/field_log_2026-06-14_to_2026-12-11.jsonl') if l.strip()]
R = [r for r in R if r['ts'][:19] <= _A.END]
for r in R:
    r['t'] = dt.datetime.fromisoformat(r['ts'][:19]); r['d'] = r.get('decoded') or {}
CAMP = [r for r in R if r['t'] < dt.datetime(2026, 6, 27) and (r['f_cnt'] or 0) <= 194]

# ====================================================================== Figure: GNSS outcomes
g = res['gnss_campaign']
import analysis as A   # re-use the exact classification
S = A.CAMP
fix_t = {'warm': [], 'cold': []}; cens = {'warm': [], 'cold': []}
for i, r in enumerate(S):
    if r['dup'] or r['wake_reason'] not in ('movimento', 'timer'):
        continue
    stt = A.receiver_state(i, S)
    if stt not in fix_t:
        continue
    if r['out'] in ('fix', 'fix_warm_sub05'):
        fix_t[stt].append(0.25 if r['out'] == 'fix_warm_sub05' else r['ttff_s'])
    else:
        cens[stt].append(30 if (r['up'] or 100) < 60 else 100)

fig, axs = plt.subplots(1, 2, figsize=(13.6 * CM, 5.4 * CM), gridspec_kw={'width_ratios': [1.25, 1], 'wspace': 0.32})
ax = axs[0]
edges = np.arange(0, 110, 10)
w = 4.0
for k, (st_, col, lab) in enumerate([('warm', BLUE, 'Receiver kept powered'), ('cold', ORANGE, 'Receiver previously off')]):
    h, _ = np.histogram(fix_t[st_], bins=edges)
    ax.bar(edges[:-1] + 5 + (k - 0.5) * w, h, w * 0.95, color=col, zorder=3,
           label=f'{lab}: {len(fix_t[st_])} fixes, {len(cens[st_])} no fix')
    ax.bar(117 + (k - 0.5) * w, len(cens[st_]), w * 0.95, color=col, zorder=3, hatch='////', edgecolor='white', lw=0)
ax.axvline(106, color=GREY, lw=0.6, ls=':')
ax.set_xticks(list(range(0, 101, 20)) + [117]); ax.set_xticklabels([str(x) for x in range(0, 101, 20)] + ['no fix'])
ax.set_xlim(-2, 126)
ax.set_xlabel('Time to first fix (s)'); ax.set_ylabel('Number of acquisition attempts'); clean(ax)
ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, 1.0), handlelength=1.2)
ax.set_ylim(0, max(np.histogram(fix_t['warm'], bins=edges)[0]) * 1.35)
tag(ax, '(a)')

ax = axs[1]
for st_, col in (('warm', BLUE), ('cold', ORANGE)):
    curve = g[st_]['curve']
    xs = [c[0] for c in curve] + [100]; ys = [c[1] for c in curve] + [curve[-1][1]]
    ax.step(xs, ys, where='post', color=col, lw=1.3, zorder=3)
    p = g[st_]['success']; lo, hi = g[st_]['ci']
    ax.text(101, ys[-1], f"{100*p:.0f}%\n({100*lo:.0f}–{100*hi:.0f}%)", color=col, fontsize=6.4, va='center', ha='left')
ax.axvline(30, color=GREY, lw=0.6, ls='--'); ax.text(31, 0.03, '30 s', color=MUTED, fontsize=6.3)
ax.set_xlim(0, 100); ax.set_ylim(0, 1); ax.set_xlabel('Time since start of acquisition (s)')
ax.set_ylabel('Cumulative probability of a fix'); clean(ax); tag(ax, '(b)')
fig.savefig(OUT + 'fig_gnss_outcomes.png'); plt.close(fig)

# ====================================================================== Figure: trip-start latency
L = res['latency_campaign']
alert = np.array(sorted(L['alert_values'])); pos = np.array(sorted(L['first_pos_values']))
n = L['trip_starts']
fig, ax = plt.subplots(figsize=(11.5 * CM, 5.0 * CM))
def ecdf(x, n):
    xs = np.r_[1, x]; ys = np.r_[0, np.arange(1, len(x) + 1) / n]
    return xs, ys
xs, ys = ecdf(pos, n)
ax.step(xs, ys, where='post', color=ORANGE, lw=1.6, label='First position', zorder=3)
xs, ys = ecdf(alert, n)
ax.step(xs, ys, where='post', color=BLUE, lw=1.0, ls=(0, (3, 1.5)), label='First message (alert)', zorder=4)
n103 = int(sum(alert >= 100))
ax.annotate(f'{n103} of {n} first messages are status messages\nsent when the acquisition gave up (no position)',
            xy=(103, 0.75), xytext=(160, 0.36), fontsize=6.2, color=MUTED,
            arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
ax.axvline(30, color=GREY, lw=0.6, ls='--'); ax.text(31, 0.02, '30 s', color=MUTED, fontsize=6.3)
ax.axvline(100, color=GREY, lw=0.6, ls=':'); ax.text(104, 0.02, 'GNSS timeout (100 s)', color=MUTED, fontsize=6.3)
ax.set_xscale('log'); ax.set_xlim(1, 3000); ax.set_ylim(0, 1)
ax.set_xticks([1, 3, 10, 30, 100, 300, 1000, 3000]); ax.set_xticklabels(['1', '3', '10', '30', '100', '300', '1000', '3000'])
ax.set_xlabel(f'Time after the wake-up at trip start (s), n = {n} trip starts'); ax.set_ylabel('Fraction of trip starts')
clean(ax); ax.legend(frameon=False, loc='upper left', bbox_to_anchor=(0.0, 1.0))
fig.savefig(OUT + 'fig_trip_start_latency.png'); plt.close(fig)

# ====================================================================== Figure: RSSI (clean)
own = [(r['t'], r['rssi_ul']) for r in CAMP if r['gateway'] == 'local-gw']
peer = [(r['t'], r['rssi_ul']) for r in CAMP if r['gateway'] != 'local-gw']
fig, ax = plt.subplots(figsize=(11.5 * CM, 4.9 * CM))
ax.axhline(-132, color=MUTED, ls='--', lw=0.8, zorder=2)
ax.text(CAMP[-1]['t'], -133.5, 'indicative SF10 sensitivity (−132 dBm)', fontsize=6.4, color=MUTED, va='top', ha='right')
ax.scatter([x[0] for x in own], [x[1] for x in own], s=12, marker='o', color=BLUE, label='Local gateway (SenseCAP M2)', zorder=3, linewidths=0)
ax.scatter([x[0] for x in peer], [x[1] for x in peer], s=14, marker='^', color=ORANGE, label='Community gateways (Packet Broker)', zorder=3, linewidths=0)
ax.set_ylabel('Uplink RSSI (dBm)'); ax.set_ylim(-145, -18)
ax.xaxis.set_major_formatter(mdates.DateFormatter('%d %b')); ax.xaxis.set_major_locator(mdates.DayLocator(interval=2)); clean(ax)
ax.legend(frameon=False, loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2, handletextpad=0.4, columnspacing=1.4)
fig.savefig(OUT + 'fig_rssi.png'); plt.close(fig)

# ====================================================================== Figure: long-term operation
S1 = [r for r in R if r['t'] < dt.datetime(2026, 8, 12)]
S2 = [r for r in R if r['t'] >= dt.datetime(2026, 11, 22, 18)]
d1 = (dt.datetime(2026, 8, 13) - dt.datetime(2026, 6, 14)).days
d2 = (dt.datetime(2026, 12, 9) - dt.datetime(2026, 11, 22)).days
fig, axs = plt.subplots(2, 2, figsize=(13.6 * CM, 7.6 * CM), sharey='row',
                        gridspec_kw={'width_ratios': [d1, d2], 'height_ratios': [1.6, 1], 'wspace': 0.05, 'hspace': 0.12})
for col, S, x0, x1 in ((0, S1, dt.datetime(2026, 6, 14), dt.datetime(2026, 8, 13)), (1, S2, dt.datetime(2026, 11, 22), dt.datetime(2026, 12, 9))):
    ax = axs[0, col]
    ax.plot([r['t'] for r in S], [r['battery_v'] for r in S], color=BLUE, lw=1.0, zorder=3)
    ax.set_xlim(x0, x1); ax.set_ylim(2.4, 4.45); clean(ax)
    ax.tick_params(labelbottom=False)
    ax2 = axs[1, col]
    cnt = collections.Counter((r['t'].date(), r['wake_reason']) for r in S if r['wake_reason'] in ('movimento', 'timer'))
    days = sorted(set(k[0] for k in cnt))
    mv = [cnt[(d, 'movimento')] for d in days]; tm = [cnt[(d, 'timer')] for d in days]
    dd = [dt.datetime.combine(d, dt.time(12)) for d in days]
    ax2.bar(dd, mv, 0.8, color=ORANGE, zorder=3, label='motion wake-ups')
    ax2.bar(dd, tm, 0.8, bottom=mv, color=GREY, zorder=3, label='timer wake-ups')
    ax2.set_xlim(x0, x1); clean(ax2)
    ax2.xaxis.set_major_formatter(mdates.DateFormatter('%d %b'))
    ax2.xaxis.set_major_locator(mdates.DayLocator(bymonthday=[1, 15]) if col == 0 else mdates.DayLocator(bymonthday=[23, 1, 8]))
    if col == 1:
        for a in (ax, ax2):
            a.spines['left'].set_visible(False); a.tick_params(left=False)
axs[0, 0].set_ylabel('Battery voltage (V)'); axs[1, 0].set_ylabel('Uplinks per day')
axs[1, 1].legend(frameon=False, loc='upper right', fontsize=6.2, handlelength=1.0)
a = axs[0, 0]
a.axvspan(dt.datetime(2026, 6, 14), dt.datetime(2026, 6, 26, 18), color='#EAF1FA', zorder=0)
a.text(dt.datetime(2026, 6, 20), 2.5, 'field\ncampaign', ha='center', fontsize=6.2, color=MUTED)
a.annotate('recharge', xy=(dt.datetime(2026, 6, 24, 19), 4.0), xytext=(dt.datetime(2026, 6, 27, 12), 4.05), fontsize=6.2,
           arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
a.annotate('partial recharges', xy=(dt.datetime(2026, 7, 7, 12), 3.6), xytext=(dt.datetime(2026, 7, 11), 4.12), fontsize=6.2,
           arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
a.annotate('battery exhausted\n(11 Aug)', xy=(dt.datetime(2026, 8, 11, 7), 2.48), xytext=(dt.datetime(2026, 7, 24), 2.55), fontsize=6.2,
           arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.5))
a.text(dt.datetime(2026, 7, 14), 4.34, 'one LoRaWAN session, frame counter 2 → 560, no reset', fontsize=6.2, ha='center', color=MUTED)
b = axs[0, 1]
b.text(dt.datetime(2026, 11, 30, 12), 2.5, 'full charge,\nstationary on a desk', ha='center', fontsize=6.2, color=MUTED)
fig.savefig(OUT + 'fig_longterm.png'); plt.close(fig)
print('figures ok')
