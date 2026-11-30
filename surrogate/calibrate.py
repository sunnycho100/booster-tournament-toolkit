"""Measure the surrogate's main physical constants on real Arena replays and print them next to the model's values.

  btt surrogate calibrate REPLAY_DIR [REPLAY_DIR ...] [--json OUT.json]

walk   live, upright robots, 0.4 s central differences (to average out gait sway): forward p99 (WALK_FWD), backward p1
       (WALK_BACK), lateral p99 (WALK_LAT), turn rate p99 (TURN_MAX), acceleration p99 (WALK_ACC)
roll   free rolls (live, ball under 0.15 m, no robot within 0.7 m, 0.2 to 6 m/s): least-squares fit of the deceleration
       dv/dt = -(ROLL_A + ROLL_B v)
kick   every kick session with contact (btt.replay.kicks): median ball speed after contact by commanded power, against
       KICK_TABLE's launch speed; and start-to-contact time T = a + b d (d = kicker to ball at the start, m)
One game gives rough numbers; ten or more give stable ones. A constant that moves far from the model is a lead, not a
fix: CALIBRATION.md says how each one was fitted and what it changed in full matches."""
import argparse
import bisect
import json
import math
from collections import defaultdict

import numpy as np

from btt.replay import kicks
from btt.replay.io import lagfit, load, touches, wrap, yaw

from . import params as P


def _live(m, F):
    lag = lagfit(F, touches(m))
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    et = [e['simTime'] + lag for e in ev]
    out = []
    for f in F:
        g = ev[max(bisect.bisect_right(et, f['time']) - 1, 0)].get('game') or {}
        out.append(g.get('state') == 'playing' and not g.get('stopped'))
    return out


def measure(dirs):
    fw, lat, turn, acc, roll, launch, timing = [], [], [], [], [], defaultdict(list), []
    for D in dirs:
        m, F = load(D)
        live = _live(m, F)
        ts = np.array([f['time'] for f in F])
        span = lambda j, h: (bisect.bisect_left(ts, ts[j] - h), min(bisect.bisect_left(ts, ts[j] + h), len(F) - 1))
        names = sorted({r['name'] for r in F[len(F) // 2]['robots']})
        pos = {n: [] for n in names}
        for f in F:
            rr = {r['name']: r for r in f['robots']}
            for n in names:
                r = rr.get(n)
                pos[n].append((r['basePosition'][0], r['basePosition'][1], yaw(r['baseQuaternion']), r.get('upDot', 1.0)) if r else None)
        B = np.array([f['ball']['position'] for f in F])
        for j in range(len(F)):
            a, b = span(j, 0.2)
            if not (live[j] and live[a] and live[b]) or ts[b] - ts[a] < 0.3:
                continue
            dt = ts[b] - ts[a]
            for n in names:
                p0, p1, pj = pos[n][a], pos[n][b], pos[n][j]
                if not (p0 and p1 and pj) or min(p0[3], p1[3], pj[3]) < 0.8:
                    continue
                vx, vy = (p1[0] - p0[0]) / dt, (p1[1] - p0[1]) / dt
                th = pj[2]
                if math.hypot(vx, vy) > 0.05:
                    fw.append(vx * math.cos(th) + vy * math.sin(th))
                    lat.append(abs(-vx * math.sin(th) + vy * math.cos(th)))
                w = abs(wrap(p1[2] - p0[2])) / dt
                if w > 0.1:
                    turn.append(w)
            # ball: speed now and 0.2 s later, robots kept clear
            c, d = span(j, 0.1)
            e = min(bisect.bisect_left(ts, ts[j] + 0.2), len(F) - 1)
            e1 = min(bisect.bisect_left(ts, ts[e] + 0.1), len(F) - 1)
            if not live[e1] or ts[d] - ts[c] < 0.15 or ts[e1] - ts[e] < 0.05:
                continue
            if max(B[c:e1 + 1, 2]) > 0.15:
                continue
            near = min((math.hypot(q[0] - B[k, 0], q[1] - B[k, 1]) for n in names for k in (c, e1) if (q := pos[n][k])), default=9)
            if near < 0.7:
                continue
            v0 = np.hypot(*(B[d, :2] - B[c, :2])) / (ts[d] - ts[c])
            e0 = max(bisect.bisect_left(ts, ts[e] - 0.1), 0)
            v1 = np.hypot(*(B[e1, :2] - B[e0, :2])) / (ts[e1] - ts[e0])
            if 0.2 <= v0 <= 6.0 and v1 > 0.05:
                roll.append((v0, (v1 - v0) / (ts[e] - ts[j])))
        # robot acceleration from speeds 0.4 s apart
        for n in names:
            for j in range(4, len(F) - 4, 2):
                a, b = span(j, 0.2)
                a2, b2 = span(b, 0.2)
                if not all(live[k] for k in (a, b, a2, b2)) or not all(pos[n][k] for k in (a, b, a2, b2)):
                    continue
                s1 = math.dist(pos[n][a][:2], pos[n][b][:2]) / max(ts[b] - ts[a], 1e-3)
                s2 = math.dist(pos[n][a2][:2], pos[n][b2][:2]) / max(ts[b2] - ts[a2], 1e-3)
                if 0.05 < s1 < 0.9 and ts[b] - ts[j] > 0.1:
                    acc.append((s2 - s1) / (ts[b] - ts[j]))
        for side in ('home', 'away'):
            for k in kicks.match(D, side)['kicks']:
                if k['who'] == 'us' and k['contact']:
                    if k.get('speed') is not None:
                        launch[k['power']].append(k['speed'])
                    timing.append((k['d0'], k['tc']))
    return fw, lat, turn, acc, roll, launch, timing


def fit(dirs):
    fw, lat, turn, acc, roll, launch, timing = measure(dirs)
    pct = lambda x, q: round(float(np.percentile(x, q)), 3) if len(x) else None
    R = dict(games=len(dirs))
    R['walk'] = dict(WALK_FWD=(pct(fw, 99), P.WALK_FWD), WALK_BACK=(-pct(fw, 1) if fw else None, P.WALK_BACK),
                     WALK_LAT=(pct(lat, 99), P.WALK_LAT), TURN_MAX=(pct(turn, 99), P.TURN_MAX), WALK_ACC=(pct(acc, 99), P.WALK_ACC),
                     n=len(fw))
    if len(roll) >= 10:
        v, a = np.array(roll).T
        A = np.c_[np.ones(len(v)), v]
        (c0, c1), *_ = np.linalg.lstsq(A, -a, rcond=None)
        R['roll'] = dict(ROLL_A=(round(float(c0), 3), P.ROLL_A), ROLL_B=(round(float(c1), 3), P.ROLL_B), n=len(v))
    else:
        R['roll'] = dict(n=len(roll))
    R['kick_speed'] = {str(p): dict(n=len(v), median=round(float(np.median(v)), 2), model=round(P.kick_speed(p), 2))
                       for p, v in sorted(launch.items())}
    if len(timing) >= 5:
        d, t = np.array(timing).T
        (a0, a1), *_ = np.linalg.lstsq(np.c_[np.ones(len(d)), d], t, rcond=None)
        R['kick_timing'] = dict(a=round(float(a0), 2), b=round(float(a1), 2), n=len(d), s1_fit='1.21 + 0.81 d')
    return R


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt surrogate calibrate', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('replays', nargs='+')
    ap.add_argument('--json')
    o = ap.parse_args(argv)
    R = fit(o.replays)
    print(f"{R['games']} games, measured against the model")
    for grp in ('walk', 'roll'):
        for k, v in R[grp].items():
            if k != 'n':
                print(f"  {k:10s} measured {v[0]}  model {v[1]}")
        print(f"  ({grp}: n {R[grp]['n']})")
    for p, v in R['kick_speed'].items():
        print(f"  kick power {p:>4s}: ball speed after contact median {v['median']} m/s (n {v['n']}), model launch {v['model']}")
    if 'kick_timing' in R:
        t = R['kick_timing']
        print(f"  kick start to contact T = {t['a']} + {t['b']} d (n {t['n']}; S1 fit {t['s1_fit']})")
    if o.json:
        json.dump(R, open(o.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
