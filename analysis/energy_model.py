# Author: Eduardo S. Ferreira (ISEL), 2026
"""Energy model of the tracker.

Daily charge Q_day = 24*I_q + N_hb*Q_rep + Q_mov (currents in mA, durations in hours),
endurance L = eta*C_nom/Q_day. Currents are the bench means; the TX current is the
SX1262 datasheet value. Run this file to print the tables used in the article.
"""
import math, json, os

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'field_campaign_2026-06.jsonl')

C_NOM = 2000.0          # mAh
ETA = 0.85
C_USE = C_NOM * ETA     # 1700 mAh
I_Q = 0.0197 + 0.13     # mA: deep sleep (measured) + accelerometer breakout LED (estimated)
I_MCU = 29.3; T_BOOT = 0.42
I_COLD = 34.1; T_ACQ = 50.0
I_TRK = 24.1
I_TX = 49.9
I_RX = 6.3; T_RX = 1.95
HB_H = 5.0
MOTION_PERIOD_MIN = 7.2  # median interval between motion reports (field)


def toa(sf, pl=47, bw=125e3, cr=1, pre=8):
    de = 1 if sf >= 11 else 0
    ts = 2 ** sf / bw
    n = 8 + max(math.ceil((8 * pl - 4 * sf + 28 + 16) / (4 * (sf - 2 * de))) * (cr + 4), 0)
    return (pre + 4.25) * ts + n * ts


def q_report(t_acq=T_ACQ, sf=10, i_acq=I_COLD):
    """Active charge of one report (mAh), excluding the quiescent floor."""
    return (T_BOOT * I_MCU + t_acq * i_acq + toa(sf) * I_TX + T_RX * I_RX) / 3600.0


def q_radio(sf=10):
    return (T_BOOT * I_MCU + toa(sf) * I_TX + T_RX * I_RX) / 3600.0


def daily(hb_h=HB_H, ride_h=0.0, variant='continuous', sf=10, t_acq=T_ACQ):
    """Mean daily charge (mAh/day)."""
    q = I_Q * 24.0 + (24.0 / hb_h) * q_report(t_acq, sf)
    n_mov = ride_h * 60.0 / MOTION_PERIOD_MIN
    if variant == 'percycle':
        q += n_mov * q_report(t_acq, sf)
    else:   # receiver tracking for the whole riding time; radio cost per report
        q += ride_h * I_TRK + n_mov * q_radio(sf)
    return q


def days(q):
    return C_USE / q


def timer_ttffs(path=DATA):
    R = [json.loads(l) for l in open(path)]
    fixes = [r['ttff_s'] for r in R if r['wake_reason'] != 'movimento' and r['gps_start'] == 'cold']
    fails = sum(1 for r in R if r['wake_reason'] != 'movimento' and r['fix_source'] == 'none')
    return fixes, fails


def timeout_curve(T, fixes, fails):
    """Mean acquisition time and fix probability for timeout T, from the timer wake-ups."""
    n = len(fixes) + fails
    t_mean = (sum(min(x, T) for x in fixes) + fails * T) / n
    p_fix = sum(1 for x in fixes if x <= T) / n
    return t_mean, p_fix


if __name__ == '__main__':
    print('I_Q', I_Q, 'q_report', q_report(), 'cycle incl sleep', q_report() + I_Q * (HB_H * 3600 - 52.4) / 3600)
    for h in (0, 0.5, 1, 2, 4):
        a, b = daily(ride_h=h, variant='percycle'), daily(ride_h=h)
        print(h, round(a, 1), round(days(a)), round(b, 1), round(days(b)))
    # reporting interval for 60 days
    for m in (15, 20, 28, 30, 60, 120, 300):
        q = daily(hb_h=m / 60)
        print('interval', m, 'min', round(q, 1), round(days(q)))
    for sf in (7, 10, 12):
        print('SF', sf, round(toa(sf) * 1000), [round(days(daily(ride_h=h, sf=sf))) for h in (0, 0.5, 1, 2, 4)])
    for h in (0, 0.5, 1, 2, 4):
        d7, d12 = days(daily(ride_h=h, sf=7)), days(daily(ride_h=h, sf=12))
        print('SF7->12 loss %', h, round(100 * (d7 - d12) / d7, 2))
    fx, fl = timer_ttffs()
    for T in (15, 30, 45, 60, 75, 90, 100, 120):
        t, p = timeout_curve(T, fx, fl)
        print('T', T, round(t, 1), round(p, 2), round(days(daily(t_acq=t))))
