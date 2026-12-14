# Author: Eduardo S. Ferreira (ISEL), 2026
"""Re-analysis of the complete Node-RED log for the MDPI revision (designs-4762207).

Input: tracker_log.jsonl (one JSON object per received uplink, 14 Jun - 8 Dec 2026).
Outputs: results.json and a printed summary. All numbers in the revision come from here.
"""
import json, math, collections, statistics as st, datetime as dt

LOG = '../../data/field_log_2026-06-14_to_2026-12-11.jsonl'
END = '2026-12-08T14:31:41'   # the paper's re-analysis covers 14 Jun - 8 Dec 2026
R = [json.loads(l) for l in open(LOG) if l.strip()]
R = [r for r in R if r['ts'][:19] <= END]
for r in R:
    r['t'] = dt.datetime.fromisoformat(r['ts'][:19])
    r['d'] = r.get('decoded') or {}
    r['up'] = r['d'].get('uptime_s')
    r['air'] = float(r['airtime'].rstrip('s')) if r.get('airtime') else None

# ------------------------------------------------------------------ helpers
def wilson(k, n, z=1.96):
    if n == 0:
        return (float('nan'),) * 3
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return p, c - h, c + h

def km(times, events):
    """Kaplan-Meier estimate of P(fix by t). events: 1 = fix at t, 0 = censored at t."""
    data = sorted(zip(times, events))
    n = len(data); s = 1.0; out = [(0, 0.0)]
    i = 0
    while i < n:
        t = data[i][0]; d = c = 0
        while i < n and data[i][0] == t:
            d += data[i][1]; c += 1 - data[i][1]; i += 1
        at_risk = n - (i - d - c)
        if d:
            s *= (1 - d / at_risk)
        out.append((t, 1 - s))
    return out

def km_median(curve):
    for t, f in curve:
        if f >= 0.5:
            return t
    return None

def boot_median_ci(x, B=5000, seed=1):
    import random
    rnd = random.Random(seed)
    m = sorted(st.median([rnd.choice(x) for _ in x]) for _ in range(B))
    return m[int(0.025 * B)], m[int(0.975 * B)]

res = {}

# ------------------------------------------------------------------ periods
CAMP = [r for r in R if r['t'] < dt.datetime(2026, 6, 27) and (r['f_cnt'] or 0) <= 194]
P1 = [r for r in R if r['t'] < dt.datetime(2026, 8, 12)]            # 14 Jun - 11 Aug, one session
P2 = [r for r in R if r['t'] >= dt.datetime(2026, 11, 22, 18, 17)]   # 22 Nov - , full charge, desk
res['dataset'] = dict(total=len(R), days_with_data=len(set(r['ts'][:10] for r in R)),
                      first=R[0]['ts'][:19], last=R[-1]['ts'][:19], campaign=len(CAMP),
                      session1=len(P1), session2=len(P2))

# ------------------------------------------------------------------ fix classification
# The firmware invalidates the cache on every motion wake-up, so a position with TTFF = 0 s
# after a motion wake-up is a fresh fix obtained in < 0.5 s by a receiver kept powered
# (TTFF is rounded to the second). Genuine cache reuse can only happen on timer wake-ups.
def outcome(r):
    if r['type'] == 'gps' and r['fix_source'] == 'cache' and r['wake_reason'] == 'movimento':
        return 'fix_warm_sub05'
    if r['type'] == 'gps' and r['fix_source'] == 'cache':
        return 'cache'
    if r['type'] == 'gps':
        return 'fix'
    return 'nofix'
for r in R:
    r['out'] = outcome(r)
res['reclass'] = dict(
    cache_labelled_all=sum(r['fix_source'] == 'cache' for r in R),
    cache_on_motion_all=sum(r['out'] == 'fix_warm_sub05' for r in R),
    genuine_cache_all=sum(r['out'] == 'cache' for r in R),
    cache_labelled_campaign=sum(r['fix_source'] == 'cache' for r in CAMP))

# receiver state before the attempt: warm if the previous transmission (consecutive frame
# counter) was a motion cycle less than 12 min earlier; cold for timer wake-ups and long gaps.
def receiver_state(i, S):
    r = S[i]
    if r['wake_reason'] != 'movimento':
        return 'cold'
    if i == 0:
        return 'unknown'
    p = S[i - 1]
    if p['f_cnt'] is None or r['f_cnt'] is None or r['f_cnt'] - p['f_cnt'] != 1:
        return 'unknown'
    gap = (r['t'] - p['t']).total_seconds()
    if p['wake_reason'] == 'movimento' and gap <= 12 * 60:
        return 'warm'
    return 'cold'

# repeated uplinks: second application frame produced in the SAME wake cycle (consecutive
# frame counter and the reception-time difference equals the uptime difference, +-3 s).
# Root cause (see LEIA-ME): a sticky MAC answer (DevStatusAns, sent ~every 24 h by the network
# server) makes the Heltec stack raise MLME_SCHEDULE_UPLINK -> deviceState = SEND, and the
# application FSM re-runs the SEND state (GNSS attempt + new frame).
dup_idx = set()
for i in range(1, len(R)):
    a, b = R[i - 1], R[i]
    if (a['f_cnt'] is not None and b['f_cnt'] is not None and b['f_cnt'] - a['f_cnt'] == 1
            and a['up'] is not None and b['up'] is not None and b['up'] > a['up']
            and abs((b['t'] - a['t']).total_seconds() - (b['up'] - a['up'])) <= 3):
        dup_idx.add(i)
for i, r in enumerate(R):
    r['dup'] = i in dup_idx

def gnss_stats(S, name):
    rows = [(i, r) for i, r in enumerate(S) if not r['dup'] and r['wake_reason'] in ('movimento', 'timer')]
    out = {}
    for state in ('warm', 'cold'):
        sel = [r for i, r in rows if receiver_state(i, S) == state]
        ok = [r for r in sel if r['out'] in ('fix', 'fix_warm_sub05')]
        k, n = len(ok), len(sel)
        p, lo, hi = wilson(k, n)
        ttff = [0.25 if r['out'] == 'fix_warm_sub05' else r['ttff_s'] for r in ok]
        # censoring time for failed attempts from the uptime (early abort ~30 s or timeout 100 s)
        cens = []
        for r in sel:
            if r['out'] == 'nofix':
                up = r['up'] or 100
                cens.append(30 if up < 60 else 100)
        curve = km(ttff + cens, [1] * len(ttff) + [0] * len(cens))
        out[state] = dict(attempts=n, fixes=k, success=p, ci=(lo, hi),
                          ttff_median_fixes=st.median(ttff) if ttff else None,
                          ttff_median_fixes_ci=boot_median_ci(ttff) if len(ttff) > 5 else None,
                          ttff_p90_fixes=sorted(ttff)[int(0.9 * (len(ttff) - 1))] if ttff else None,
                          km_median=km_median(curve), n_censored=len(cens),
                          frac_fix_within_30s=wilson(sum(t <= 30 for t in ttff), n),
                          curve=curve)
    out['unknown_state'] = sum(1 for i, r in rows if receiver_state(i, S) == 'unknown')
    by = collections.Counter((receiver_state(i, S), r['wake_reason'], r['out']) for i, r in rows)
    out['table'] = {f'{a}|{b}|{c}': v for (a, b, c), v in sorted(by.items())}
    return out

res['gnss_campaign'] = gnss_stats(CAMP, 'campaign')
res['gnss_all'] = gnss_stats(R, 'all')

# ------------------------------------------------------------------ trip starts and latency
def trip_starts(S):
    out = []
    for i, r in enumerate(S):
        if r['wake_reason'] != 'movimento' or r['dup']:
            continue
        prev = S[i - 1] if i else None
        gap = (r['t'] - prev['t']).total_seconds() if prev else 1e9
        if gap > 3600:
            lost_before = (r['f_cnt'] - prev['f_cnt'] - 1) if prev and prev['f_cnt'] is not None and r['f_cnt'] is not None else None
            out.append((i, r, lost_before))
    return out

def latency(S, name):
    ts = trip_starts(S)
    n = len(ts)
    alert = [r['up'] for _, r, _ in ts if r['up'] is not None]
    pos = [r['up'] for _, r, _ in ts if r['out'] in ('fix', 'fix_warm_sub05')]
    first_pos = []
    for i, r, _ in ts:            # first position of the trip (this or following uplinks of the same trip)
        t_wake = r['t'] - dt.timedelta(seconds=r['up'] or 0)
        for j in range(i, min(i + 12, len(S))):
            q = S[j]
            if j > i and (q['t'] - S[j - 1]['t']).total_seconds() > 3600:
                break
            if q['out'] in ('fix', 'fix_warm_sub05'):
                first_pos.append((q['t'] - t_wake).total_seconds())
                break
        else:
            first_pos.append(None)
    return dict(trip_starts=n,
                alert_wake_to_tx_median=st.median(alert) if alert else None,
                alert_within_30s=wilson(sum(a <= 30 for a in alert), n),
                position_in_first_msg=wilson(len(pos), n),
                position_in_first_msg_within_30s=wilson(sum(a <= 30 for a in pos), n),
                first_position_any_msg_within_120s=wilson(sum(1 for x in first_pos if x is not None and x <= 120), n),
                first_position_any_msg_median=st.median([x for x in first_pos if x is not None]) if any(first_pos) else None,
                trips_without_position=sum(1 for x in first_pos if x is None),
                alert_values=alert, first_pos_values=[x for x in first_pos if x is not None],
                starts_with_lost_frames_before=sum(1 for _, _, lb in ts if lb))

res['latency_campaign'] = latency(CAMP, 'campaign')
res['latency_all'] = latency(R, 'all')

# ------------------------------------------------------------------ delivery
def pdr(S):
    f = [r['f_cnt'] for r in S if r['f_cnt'] is not None]
    tx = max(f) - min(f) + 1
    rx = len(set(f))
    gaps = [b - a - 1 for a, b in zip(f, f[1:]) if b - a > 1]
    return dict(transmitted=tx, received=rx, pdr=wilson(rx, tx), lost=tx - rx,
                gaps=len(gaps), gap_sizes=dict(collections.Counter(gaps)), longest_gap=max(gaps) if gaps else 0)
res['pdr_campaign'] = pdr(CAMP)
res['pdr_session1'] = pdr(P1)
res['pdr_session2'] = pdr(P2)

# ------------------------------------------------------------------ duplicates
D = [R[i] for i in sorted(dup_idx)]
res['duplicates'] = dict(
    all=len(D), campaign=sum(1 for r in D if r in CAMP),
    gps_cycles_all=sum(1 for r in R if r['type'] == 'gps' and not r['dup']),
    on_status_messages=sum(1 for r in D if r['type'] != 'gps'),
    after_motion=sum(1 for r in D if r['wake_reason'] == 'movimento'),
    after_timer=sum(1 for r in D if r['wake_reason'] == 'timer'),
    uptime_delta_s=sorted(set(r['up'] - R[i - 1]['up'] for i, r in zip(sorted(dup_idx), D))),
    downlinks_received_whole_log=sum(1 for r in R if (r['d'].get('rssi_dl') or 0) != 0),
    airtime_s_all=sum(r['air'] for r in D),
    charge_mAh_all=sum(r['air'] for r in D) * 49.9 / 3600)

# ------------------------------------------------------------------ airtime, FUP and duty cycle per sub-band
def subband(f):
    f = int(f)
    return '868.0-868.6 MHz' if 868_000_000 <= f <= 868_600_000 else '865.0-868.0 MHz'
day_air = collections.defaultdict(float)
for r in R:
    day_air[r['ts'][:10]] += r['air']
worst_day = max(day_air.items(), key=lambda kv: kv[1])
# worst 1-hour sliding window per sub-band (ETSI duty cycle is per sub-band; received frames only,
# so lost frames are added with the same airtime as an upper bound)
bands = collections.defaultdict(list)
for r in R:
    bands[subband(r['freq'])].append((r['t'], r['air']))
worst_hour = {}
for b, L in bands.items():
    L.sort(); best = 0; j = 0; acc = 0
    for i in range(len(L)):
        acc += L[i][1]
        while (L[i][0] - L[j][0]).total_seconds() > 3600:
            acc -= L[j][1]; j += 1
        best = max(best, acc)
    worst_hour[b] = dict(airtime_s=best, duty_cycle_pct=100 * best / 3600)
camp_days = collections.defaultdict(float)
for r in CAMP:
    camp_days[r['ts'][:10]] += r['air']
res['airtime'] = dict(
    per_frame_s=sorted(set(round(r['air'], 4) for r in R)),
    worst_day_received=dict(day=worst_day[0], airtime_s=worst_day[1]),
    worst_day_campaign=max(camp_days.items(), key=lambda kv: kv[1]),
    worst_hour_per_subband=worst_hour,
    channels=dict(collections.Counter(int(r['freq']) for r in R)))

# ------------------------------------------------------------------ long-term operation
def counters(r):
    return tuple(r['d'].get(k) for k in ('reset_cnt_brownout', 'reset_cnt_wdt', 'reset_cnt_poweron'))
res['longterm'] = dict(
    session1_days=(P1[-1]['t'] - P1[0]['t']).total_seconds() / 86400,
    session1_fcnt=(P1[0]['f_cnt'], P1[-1]['f_cnt']),
    session1_counters_first_last=(counters(P1[0]), counters(P1[-1])),
    session2_counters=(counters(P2[0]), counters(P2[-1])),
    crashes_flagged=sum(1 for r in R if r.get('had_crash')))

# ------------------------------------------------------------------ desk period (stationary device)
mot = [r for r in P2 if r['wake_reason'] == 'movimento' and not r['dup']]
days2 = (P2[-1]['t'] - P2[0]['t']).total_seconds() / 86400
ep = 0; prev = None
for r in mot:
    if prev is None or (r['t'] - prev['t']).total_seconds() > 1800:
        ep += 1
    prev = r
res['desk'] = dict(days=days2, motion_uplinks=len(mot), episodes=ep, episodes_per_day=ep / days2,
                   motion_uplinks_per_day=len(mot) / days2,
                   battery=(P2[0]['battery_v'], P2[-1]['battery_v']))

# ------------------------------------------------------------------ energy reconstruction
I_Q, I_ACT, I_WARM = 0.15, 31.0, 24.1
def energy(S):
    T = (S[-1]['t'] - S[0]['t']).total_seconds() / 3600
    # wake-cycle duration = uptime of the LAST frame of the wake (a repeated frame carries the full duration)
    up = sum((S[k + 1]['up'] if k + 1 < len(S) and S[k + 1]['dup'] and S[k + 1]['up'] else (r['up'] or 0))
             for k, r in enumerate(S) if not r['dup'])
    mot = sum(1 for r in S if r['wake_reason'] == 'movimento' and not r['dup'])
    q_act = up * I_ACT / 3600
    q_warm = mot * 420 * I_WARM / 3600
    q_q = I_Q * T
    return dict(days=T / 24, uptime_h=up / 3600, q_active=q_act, q_warm=q_warm, q_quiescent=q_q,
                total=q_act + q_warm + q_q, per_day=(q_act + q_warm + q_q) / (T / 24),
                v_start=S[0]['battery_v'], v_end=S[-1]['battery_v'])
res['energy'] = dict(
    campaign_to_recharge=energy([r for r in CAMP if r['t'] < dt.datetime(2026, 6, 24, 17)]),
    jul7_aug11=energy([r for r in R if dt.datetime(2026, 7, 7, 17) <= r['t'] < dt.datetime(2026, 8, 12)]),
    nov22_now=energy(P2))

import os; os.makedirs('../../results/revision', exist_ok=True)
json.dump(res, open('../../results/revision/results.json', 'w'), indent=1, default=str)

# ------------------------------------------------------------------ printed summary
def pct(w):
    return f"{100*w[0]:.1f}% (IC95% {100*w[1]:.1f}–{100*w[2]:.1f}%)"
print('DATASET', res['dataset'])
print('RECLASS', res['reclass'])
for k in ('gnss_campaign', 'gnss_all'):
    g = res[k]
    for s in ('warm', 'cold'):
        x = g[s]
        print(k, s, 'tentativas', x['attempts'], 'fixes', x['fixes'], 'sucesso', pct((x['success'], *x['ci'])),
              'TTFF med (fixes)', x['ttff_median_fixes'], x['ttff_median_fixes_ci'], 'p90', x['ttff_p90_fixes'],
              'KM med', x['km_median'], 'censurados', x['n_censored'], '<=30s', pct(x['frac_fix_within_30s']))
    print(k, 'unknown', g['unknown_state']); print(k, g['table'])
for k in ('latency_campaign', 'latency_all'):
    L = res[k]
    print(k, 'arranques', L['trip_starts'], 'alerta med', L['alert_wake_to_tx_median'], 'alerta<=30s', pct(L['alert_within_30s']),
          'pos 1a msg', pct(L['position_in_first_msg']), 'pos 1a msg <=30s', pct(L['position_in_first_msg_within_30s']),
          '1a pos <=120s', pct(L['first_position_any_msg_within_120s']), 'med 1a pos', L['first_position_any_msg_median'],
          'sem pos', L['trips_without_position'], 'perdas antes', L['starts_with_lost_frames_before'])
for k in ('pdr_campaign', 'pdr_session1', 'pdr_session2'):
    p = res[k]; print(k, p['received'], '/', p['transmitted'], pct(p['pdr']), 'gaps', p['gap_sizes'], 'maior', p['longest_gap'])
print('DUP', res['duplicates'])
print('AIR', {k: v for k, v in res['airtime'].items() if k != 'channels'})
print('LONG', res['longterm'])
print('DESK', res['desk'])
for k, v in res['energy'].items():
    print('ENERGY', k, {a: round(b, 2) if isinstance(b, float) else b for a, b in v.items()})
