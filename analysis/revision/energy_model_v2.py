# Author: Eduardo S. Ferreira (ISEL), 2026
"""Energy model v2 for the MDPI revision (designs-4762207).

Replaces the bench currents of analysis.py (I_q 0.15, I_act 31.0, I_warm 24.1, TX 49.9 mA) by
complete-device currents measured at the battery terminals in E0a (multimeter in series with the
cell, 13 Dec 2026, resultados/E0a_fases.txt), and re-runs:
  1. energy reconstruction of the field periods (v1.1), checked against the observed discharges;
  2. the 64 repeated uplinks (reviewer point 7);
  3. E5/E6 phase charge converted from USB (5 V) to battery-equivalent;
  4. endurance projections (parked, 0.5/1/2/4 h riding, continuous tracking vs power cycling);
  5. airtime budget with reserve (reviewer point 8).
Input: ensaios/brutos/tracker_log_2026-12-13.jsonl if present, otherwise ../tracker_log.jsonl.
Output: resultados/modelo_energia_v2.json and a printed summary.
"""
import json, os, csv, datetime as dt, statistics as st, collections

HERE = os.path.dirname(os.path.abspath(__file__))
REV = os.path.normpath(os.path.join(HERE, '..'))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
LOG = os.path.join(REPO, 'data', 'field_log_2026-06-14_to_2026-12-11.jsonl')
CUT = dt.datetime(2026, 12, 11, 20, 45)          # last field-firmware (v1.1) frame: 11 Dec 20:43:32

R = []
for l in open(LOG):
    if not l.strip():
        continue
    r = json.loads(l)
    r['t'] = dt.datetime.fromisoformat(r['ts'][:19])
    r['d'] = r.get('decoded') or {}
    if r['t'] >= CUT or 'fw' in r['d']:          # keep v1.1 only
        continue
    r['up'] = r['d'].get('uptime_s')
    r['air'] = float(r['airtime'].rstrip('s'))
    R.append(r)
R.sort(key=lambda r: r['t'])
dup = set()
for i in range(1, len(R)):
    a, b = R[i - 1], R[i]
    if (a['f_cnt'] is not None and b['f_cnt'] is not None and b['f_cnt'] - a['f_cnt'] == 1
            and a['up'] is not None and b['up'] is not None and b['up'] > a['up']
            and abs((b['t'] - a['t']).total_seconds() - (b['up'] - a['up'])) <= 3):
        dup.add(i)
for i, r in enumerate(R):
    r['dup'] = i in dup

# ---------------------------------------------------------------- currents (mA)
E0A = dict(mcu=35.59, rx=42.18, tx=145.78, gnss=77.61, warm=41.75, sleep=1.14)   # battery side, E0a
IQ = dict(lo=0.60, hi=1.14)      # lo: 0.9 mA USB before any trip (E5 A1, E6 B1) x 0.67; hi: E0a phase F
OLD = dict(q=0.15, act=31.0, warm=24.1, tx=49.9)
NOM, CAP = 2000.0, 1700.0
WARM_S = 420

def wakes(S):
    W = []
    for r in S:
        if r['dup'] and W:
            W[-1]['up'] = r['up'] or W[-1]['up']; W[-1]['air'] += r['air']; W[-1]['n'] += 1
        else:
            W.append(dict(t=r['t'], reason=r['wake_reason'], up=r['up'] or 0, air=r['air'], n=1))
    return W

def lost_frames(S):
    m = 0
    for a, b in zip(S, S[1:]):
        if a['f_cnt'] is not None and b['f_cnt'] is not None and b['f_cnt'] > a['f_cnt']:
            m += b['f_cnt'] - a['f_cnt'] - 1
    return m

def reconstruct(t0, t1, label, observed):
    S = [r for r in R if t0 <= r['t'] < t1]
    W = wakes(S)
    T = (t1 - t0).total_seconds() / 3600
    up = sum(w['up'] for w in W); air = sum(w['air'] for w in W)
    mot = sum(1 for w in W if w['reason'] == 'movimento')
    lost = lost_frames(S)
    old = (up * OLD['act'] + mot * WARM_S * OLD['warm']) / 3600 + OLD['q'] * T
    act = (up * E0A['gnss'] + air * (E0A['tx'] - E0A['gnss'])) / 3600
    warm = mot * WARM_S * E0A['warm'] / 3600
    busy_h = (up + mot * WARM_S) / 3600
    per_wake = (act + warm) / len(W)
    out = dict(label=label, start=str(t0), end=str(t1), days=T / 24, frames=len(S), wakes=len(W),
               motion_wakes=mot, active_h=up / 3600, lost_frames=lost,
               v_first=S[0]['battery_v'], v_last=S[-1]['battery_v'], observed=observed,
               old_model_mAh=old, active_mAh=act, warm_mAh=warm, lost_corr_mAh=lost * per_wake)
    for k, iq in IQ.items():
        q = iq * (T - busy_h)
        out[f'quiescent_{k}_mAh'] = q
        out[f'total_{k}_mAh'] = act + warm + q + lost * per_wake
        out[f'mean_current_{k}_mA'] = out[f'total_{k}_mAh'] / T
    return out

SEG = [
    (dt.datetime(2026, 6, 14, 17, 0), dt.datetime(2026, 6, 24, 17, 0), 'A campanha 14-24 Jun',
     '4.11 -> 3.31 V; recarga a 24 Jun (descarga parcial)'),
    (dt.datetime(2026, 6, 24, 21, 0), dt.datetime(2026, 7, 7, 8, 25), 'B 24 Jun-7 Jul',
     'carregada até 4.14 V (carga ~2 h, nível inicial incerto) -> bateria vazia (2.8-2.9 V)'),
    (dt.datetime(2026, 7, 7, 17, 0), dt.datetime(2026, 8, 11, 7, 10), 'C 7 Jul-11 Ago',
     'recarregada (3.87 V, nível inicial incerto) -> brownout a 11 Ago (2.48 V)'),
    (dt.datetime(2026, 11, 22, 18, 17), CUT, 'D 22 Nov-11 Dez (secretaria)',
     '3.90 -> 3.68 V; descarga parcial, terminada para os ensaios'),
]
res = dict(log=os.path.basename(LOG), log_last=str(R[-1]['t']), currents_battery_mA=E0A, iq_range_mA=IQ,
           old_currents_mA=OLD)
res['reconstruction'] = [reconstruct(*s) for s in SEG]

# ---------------------------------------------------------------- repeated uplinks (point 7)
D = []
for i in sorted(dup):
    a, b = R[i - 1], R[i]
    extra = b['up'] - a['up']
    q = (extra * E0A['gnss'] + b['air'] * (E0A['tx'] - E0A['gnss'])) / 3600
    q_old = (extra * OLD['act'] + b['air'] * OLD['tx']) / 3600
    D.append(dict(t=str(b['t']), type=b['type'], reason=b['wake_reason'], extra_s=extra, air=b['air'],
                  cls='short' if extra <= 10 else 'long', q=q, q_old=q_old))
cal_days = (R[-1]['t'] - R[0]['t']).total_seconds() / 86400
P1 = [r for r in R if r['t'] < dt.datetime(2026, 8, 12)]
P2 = [r for r in R if r['t'] >= dt.datetime(2026, 11, 22, 18, 17)]
op_days = ((P1[-1]['t'] - P1[0]['t']) + (P2[-1]['t'] - P2[0]['t'])).total_seconds() / 86400
cls = {}
for c in ('short', 'long'):
    X = [d for d in D if d['cls'] == c]
    cls[c] = dict(n=len(X), extra_s_median=st.median(d['extra_s'] for d in X),
                  q_mean_mAh=st.mean(d['q'] for d in X), q_old_mean_mAh=st.mean(d['q_old'] for d in X))
tot = sum(d['q'] for d in D)
res['repeats'] = dict(n=len(D), by_type=dict(collections.Counter(d['type'] for d in D)),
                      by_reason=dict(collections.Counter(d['reason'] for d in D)), classes=cls,
                      extra_active_s=sum(d['extra_s'] for d in D), airtime_s=sum(d['air'] for d in D),
                      total_mAh=tot, total_old_mAh=sum(d['q_old'] for d in D), mean_mAh=tot / len(D),
                      calendar_days=cal_days, operating_days=op_days,
                      per_calendar_day_mAh=tot / cal_days, per_operating_day_mAh=tot / op_days,
                      repeats_per_operating_day=len(D) / op_days)

# ---------------------------------------------------------------- heartbeat charge (timer wakes, v1.1)
TW = [w for w in wakes(R) if w['reason'] == 'timer']
hb_up = st.median(w['up'] for w in TW)
Q_HB = (hb_up * E0A['gnss'] + 0.534528 * (E0A['tx'] - E0A['gnss'])) / 3600
res['heartbeat'] = dict(n=len(TW), uptime_median_s=hb_up, q_mAh=Q_HB)

# ---------------------------------------------------------------- E5/E6: USB -> battery equivalent
def fac(i):
    if i < 5: return 0.68
    if i < 30: return 0.68 + (i - 5) / 25 * 0.32
    if i < 44: return 1.0
    if i < 60: return 0.885
    if i < 110: return 0.965
    return 1.11

def phases(path, P):
    rows = list(csv.DictReader(open(path)))
    t = [float(r['epoch']) for r in rows]; i = [float(r['current_A']) * 1000 for r in rows]
    v = [float(r['voltage_V']) for r in rows]
    out = {}
    for name, a, b in P:
        ta = dt.datetime(2026, 12, 13, *a, tzinfo=dt.timezone.utc).timestamp()
        tb = dt.datetime(2026, 12, 13, *b, tzinfo=dt.timezone.utc).timestamp()
        qu = qb = e = 0.0
        for k in range(1, len(t)):
            if ta <= t[k] < tb:
                h = (t[k] - t[k - 1]) / 3600
                qu += i[k] * h; qb += i[k] * fac(i[k]) * h; e += i[k] * v[k] * h
        dur = (tb - ta) / 3600
        out[name] = dict(min=dur * 60, usb_mAh=qu, usb_mWh=e, bat_mAh=qb, bat_mean_mA=qb / dur)
    return out
res['E5'] = phases(os.path.join(REPO, 'data', 'experiments_2026-12', 'park_ride_continuous_tracking_usb_meter.csv'),
                   [('A1 parado', (15, 47), (16, 7)), ('A2 viagem', (16, 7), (16, 42)), ('A3 parado', (16, 42), (17, 2))])
res['E6'] = phases(os.path.join(REPO, 'data', 'experiments_2026-12', 'park_ride_power_cycling_usb_meter.csv'),
                   [('B1 parado', (17, 17), (17, 37)), ('B2 viagem', (17, 37), (18, 12)), ('B3 parado', (18, 12), (18, 32))])

# ---------------------------------------------------------------- endurance projections
I_RIDE = dict(continuo=res['E5']['A2 viagem']['bat_mean_mA'], ciclo=res['E6']['B2 viagem']['bat_mean_mA'])
TRIPEND = dict(continuo=res['E5']['A3 parado']['bat_mAh'] - IQ['hi'] * 20 / 60,
               ciclo=res['E6']['B3 parado']['bat_mAh'] - IQ['hi'] * 20 / 60)
Q_MAC = res['repeats']['mean_mAh']
proj = []
for iqk, iq in IQ.items():
    for strat in ('continuo', 'ciclo'):
        for h in (0, 0.5, 1, 2, 4):
            trips = 0 if h == 0 else 2
            n_hb = 1 if h == 0 else 2
            q = (iq * (24 - h) + n_hb * Q_HB + 1 * Q_MAC + I_RIDE[strat] * h + trips * TRIPEND[strat])
            proj.append(dict(iq=iqk, strategy=strat, ride_h=h, q_day_mAh=q, days=CAP / q))
res['projection'] = dict(i_ride_mA=I_RIDE, trip_end_mAh=TRIPEND, q_hb=Q_HB, q_mac=Q_MAC, cap=CAP, rows=proj,
                         old=dict(parked=286, continuo=[95, 57, 32, 17], ciclo=[215, 172, 122, 78]))

# ---------------------------------------------------------------- airtime budget (point 8, firmware v1.2, SF10)
POS, ALR, ALV = 0.657408, 0.411648, 0.534528
B, RES_S = 30.0, 6.0; SHARE = B - RES_S; T_MOV = 7.2
n80 = int(0.8 * SHARE // POS); t80 = n80 * T_MOV / 60
n_rest = int((SHARE - n80 * POS) // POS); t_rest = n_rest * 2 * T_MOV / 60
typ = 60 / T_MOV * POS + 2 * POS + 2 * ALR + 4 * ALV
res['airtime'] = dict(frames_s=dict(position=POS, alert=ALR, alive=ALV), budget_s=B, reserve_s=RES_S,
                      motion_share_s=SHARE, reports_to_80pct=n80, riding_h_to_80pct=t80,
                      reports_after_80pct=n_rest, riding_h_after_80pct=t_rest,
                      reserve_use=dict(heartbeats_max=5, hb_s=5 * ALV, alerts_left=int((RES_S - 5 * ALV) // ALR)),
                      typical_1h_2trips_s=typ, typical_pct=100 * typ / B,
                      worst_hour_duty_pct=100 * (60 / T_MOV) * POS / 3600,
                      charge_per_tx_8B_mAh={sf: a * E0A['tx'] / 3600 for sf, a in
                                            (('SF7', 0.056576), ('SF10', 0.370688), ('SF12', 1.482752))})

os.makedirs(os.path.join(REPO, 'results', 'revision'), exist_ok=True)
OUT = os.path.join(REPO, 'results', 'revision', 'energy_model_v2.json')
json.dump(res, open(OUT, 'w'), indent=1, default=str)

# ---------------------------------------------------------------- summary
print('log', res['log'], 'até', res['log_last'])
for s in res['reconstruction']:
    print(f"{s['label']:30s} {s['days']:5.1f} d  wakes {s['wakes']:4d} mot {s['motion_wakes']:3d} perdidas {s['lost_frames']:3d}"
          f"  antigo {s['old_model_mAh']:6.0f}  novo {s['total_lo_mAh']:6.0f}-{s['total_hi_mAh']:6.0f} mAh"
          f"  ({s['mean_current_lo_mA']:.2f}-{s['mean_current_hi_mA']:.2f} mA)  [{s['observed']}]")
rp = res['repeats']
print('REPETIDAS', rp['n'], rp['by_type'], rp['by_reason'], {k: (v['n'], v['extra_s_median'], round(v['q_mean_mAh'], 3)) for k, v in rp['classes'].items()},
      f"total {rp['total_mAh']:.1f} mAh (antigo {rp['total_old_mAh']:.1f}) media {rp['mean_mAh']:.2f}",
      f"/dia cal {rp['per_calendar_day_mAh']:.2f} ({rp['calendar_days']:.1f} d) /dia op {rp['per_operating_day_mAh']:.2f} ({rp['operating_days']:.1f} d)")
print('HEARTBEAT', res['heartbeat'])
for e in ('E5', 'E6'):
    for k, v in res[e].items():
        print(e, k, {a: round(b, 2) for a, b in v.items()})
print('I_RIDE', I_RIDE, 'TRIPEND', TRIPEND)
for r in proj:
    print(f"Iq {r['iq']} {r['strategy']:8s} {r['ride_h']:>3} h  {r['q_day_mAh']:6.1f} mAh/d  {r['days']:6.1f} d")
print('AIRTIME', json.dumps(res['airtime'], indent=0))
