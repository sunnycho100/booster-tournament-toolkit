"""Scene files for the injector from real replay moments: each scene starts the official sim at a real state.

  btt injector scenes OUT_DIR REPLAY_DIR --team TEAM --goals-against [--variants real] [--reps 8] [--per-chunk 40]
  btt injector scenes OUT_DIR REPLAY_DIR --team TEAM --at 95.5,210 [--lead 0-8]
  btt injector scenes OUT_DIR --cases CASES.json [--lead 0-8]          (cases from btt behaviour cases)

The team under test becomes sim team 1 (robot1 to robot3, its goal at x -7); the other team is robot4 to robot6.
Start frame: the latest moment LEAD before the event where the ball is still (under 0.3 m/s, below 0.2 m), else the
slowest one, because the sim cannot start a rolling ball. --lead defaults to 4-12 s before a goal and 0-8 s before an
--at or case moment. Robots off the pitch at the start frame are picked up for the trial.
Variants: real; move:P:DX:DY (our robot P starts DX, DY m from its real spot); goalside:P (our robot P between the ball
and our goal, 1.2 m from the ball, facing it); grid = every move of 1 m for P 1 to 3, plus goalside for each.
Writes OUT_DIR/scenes.json (one record per scene) and OUT_DIR/chunk_NN.json, the files the injector reads, each
with --per-chunk trials: every rep of every scene and variant, shuffled per rep so drift in an agent's in-match memory
hits every variant alike. Trial ids are SCENE_KEY|VARIANT|REP."""
import argparse
import bisect
import json
import math
import os
import random

from btt.replay.io import attack_sign, clock_fn, lagfit, load, side_of, touches, wrap, yaw

HL, HW = 7.0, 4.5


def norm_frames(D, team):
    """The replay with the team under test as sim team 1: [{t, clock, ball (x, y, z), rob {robotN: [x, y, yaw]}, off,
    setplay, kicking}] and the team's side."""
    m, F = load(D)
    us = side_of(m, team)
    s = attack_sign(F, us)
    lag = lagfit(F, touches(m))
    clk = clock_fn(m, lag)
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    et = [e['simTime'] + lag for e in ev]
    out = []
    for f in F:
        g = ev[max(bisect.bisect_right(et, f['time']) - 1, 0)].get('game') or {}
        rob, off = {}, []
        for r in f['robots']:
            n = f"robot{r['playerNumber'] + (0 if r['side'] == us else 3)}"
            x, y = s * r['basePosition'][0], s * r['basePosition'][1]
            rob[n] = [round(x, 3), round(y, 3), round(wrap(yaw(r['baseQuaternion']) + (0.0 if s > 0 else math.pi)), 3)]
            if abs(x) > HL + 0.6 or abs(y) > HW + 0.05:
                off.append(n)
        b = f['ball']['position']
        ks = g.get('kickingSide')
        out.append(dict(t=f['time'], clock=clk(f['time']), ball=(s * b[0], s * b[1], b[2]), rob=rob, off=sorted(off),
                        setplay=g.get('setPlay') or 'noSetPlay', kicking=None if not ks else 'home' if ks == us else 'away'))
    return out, us, m, lag


def start_frame(frames, t_event, lo, hi):
    ts = [f['t'] for f in frames]
    a, b = bisect.bisect_left(ts, t_event - hi), bisect.bisect_right(ts, t_event - lo)
    if a >= b:
        return None, None
    speed = lambda i: math.dist(frames[i]['ball'][:2], frames[min(i + 5, len(frames) - 1)]['ball'][:2]) / max(
        frames[min(i + 5, len(frames) - 1)]['t'] - frames[i]['t'], 1e-3)
    still = [i for i in range(a, b) if speed(i) < 0.3 and frames[i]['ball'][2] < 0.2]
    k = still[-1] if still else min(range(a, b), key=speed)
    return k, round(speed(k), 2)


def scene(frames, k, key, **meta):
    f = frames[k]
    return dict(key=key, t_start=f['t'], clock_start=round(f['clock'], 2), ball=[round(f['ball'][0], 3), round(f['ball'][1], 3),
                max(0.11, round(f['ball'][2], 3))], robots=f['rob'], off=f['off'], setplay=f['setplay'], kicking=f['kicking'], **meta)


def variants(spec):
    out = []
    for v in spec.split(','):
        if v == 'grid':
            out += [f'move:{p}:{dx}:{dy}' for p in (1, 2, 3) for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1))]
            out += [f'goalside:{p}' for p in (1, 2, 3)]
        else:
            out.append(v)
    return out


def apply(sc, var):
    """Robot poses of a scene under a variant, or None when the variant leaves the field or lands on a robot or the ball."""
    rob = {k: list(v) for k, v in sc['robots'].items()}
    p = var.split(':')
    if p[0] == 'real':
        return rob
    name = f'robot{p[1]}'
    if name in sc['off']:
        return None
    bx, by = sc['ball'][:2]
    if p[0] == 'move':
        x, y, th = rob[name][0] + float(p[2]), rob[name][1] + float(p[3]), rob[name][2]
    elif p[0] == 'goalside':
        gx, gy = -HL - bx, -by
        n = math.hypot(gx, gy) or 1.0
        x, y = bx + 1.2 * gx / n, by + 1.2 * gy / n
        th = math.atan2(by - y, bx - x)
    else:
        raise ValueError(f'unknown variant {var}')
    if abs(x) > HL - 0.1 or abs(y) > HW - 0.1:
        return None
    if any(math.hypot(x - q[0], y - q[1]) < 0.45 for k, q in rob.items() if k != name) or math.hypot(x - bx, y - by) < 0.3:
        return None                                    # on top of another robot or the ball: the physics would throw them apart
    rob[name] = [round(x, 2), round(y, 2), round(th, 2)]
    return rob


def from_replay(D, team, goals_against=False, at=(), lead=None):
    frames, us, m, lag = norm_frames(D, team)
    game = os.path.basename(os.path.abspath(D))
    out = []
    if goals_against:
        lo, hi = lead or (4.0, 12.0)
        for e in sorted(m['events'], key=lambda e: e['simTime']):
            if e['type'] == 'goal' and (e.get('actor') or {}).get('side') not in (us, None):
                k, v = start_frame(frames, e['simTime'] + lag, lo, hi)
                if k is not None:
                    out.append(scene(frames, k, f"{game}_g{e['simTime']:.0f}", game=game, kind='goal_against',
                                     lead=round(e['simTime'] + lag - frames[k]['t'], 1), ball_speed=v))
    lo, hi = lead or (0.0, 8.0)
    clocks = [f['clock'] for f in frames]
    for c in at:
        j = min(range(len(frames)), key=lambda i: abs(clocks[i] - c))
        k, v = start_frame(frames, frames[j]['t'], lo, hi)
        if k is not None:
            out.append(scene(frames, k, f'{game}_c{c:.0f}', game=game, kind='moment', lead=round(frames[j]['t'] - frames[k]['t'], 1), ball_speed=v))
    return out


def from_cases(path, lead=None):
    lo, hi = lead or (0.0, 8.0)
    out, cache = [], {}
    for c in json.load(open(path)):
        if c['replay'] not in cache:
            cache[c['replay']] = norm_frames(c['replay'], c['our_side'])
        frames = cache[c['replay']][0]
        k, v = start_frame(frames, c['event']['t'], lo, hi)
        if k is not None:
            out.append(scene(frames, k, c['id'], game=c['game'], kind=c['kind'], expected=c.get('expected'),
                             lead=round(c['event']['t'] - frames[k]['t'], 1), ball_speed=v))
    return out


def chunks(S, var_spec='real', reps=8, per_chunk=40, settle=2.5, dur=15.0):
    trials = []
    for rep in range(reps):
        block = [dict(id=f"{s['key']}|{var}|{rep}", ball=s['ball'], robots=rob, off=s['off'], setplay=s['setplay'], kicking=s['kicking'])
                 for s in S for var in variants(var_spec) if (rob := apply(s, var))]
        random.Random(rep).shuffle(block)
        trials += block
    return [dict(settle=settle, dur=dur, trials=trials[c:c + per_chunk]) for c in range(0, len(trials), per_chunk)]


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt injector scenes', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('replays', nargs='*')
    ap.add_argument('--team', help='team under test: home, away, team name or externalTeamId')
    ap.add_argument('--goals-against', action='store_true')
    ap.add_argument('--at', default='', help='game-clock seconds, comma separated')
    ap.add_argument('--cases', help='btt behaviour cases JSON')
    ap.add_argument('--lead', help='LO-HI seconds before the event to look for the still-ball start')
    ap.add_argument('--variants', default='real')
    ap.add_argument('--reps', type=int, default=8)
    ap.add_argument('--per-chunk', type=int, default=40)
    ap.add_argument('--settle', type=float, default=2.5, help='s of placement before each trial runs')
    ap.add_argument('--dur', type=float, default=15.0, help='s each trial runs')
    o = ap.parse_args(argv)
    lead = tuple(map(float, o.lead.split('-'))) if o.lead else None
    S = []
    if o.cases:
        S += from_cases(o.cases, lead)
    for D in o.replays:
        if not o.team:
            ap.error('--team is needed with a replay')
        S += from_replay(D, o.team, o.goals_against, [float(x) for x in o.at.split(',') if x], lead)
    if not S:
        ap.error('no scenes: give --goals-against, --at or --cases (and check the lead window)')
    os.makedirs(o.out, exist_ok=True)
    json.dump(S, open(os.path.join(o.out, 'scenes.json'), 'w'), indent=1)
    C = chunks(S, o.variants, o.reps, o.per_chunk, o.settle, o.dur)
    for i, c in enumerate(C):
        json.dump(c, open(os.path.join(o.out, f'chunk_{i:02d}.json'), 'w'))
    for s in S:
        print(f"  {s['key']} lead {s['lead']} s, ball {s['ball_speed']} m/s at the start, {s['setplay']}, off {s['off']}")
    print(f"{len(S)} scenes, {sum(len(c['trials']) for c in C)} trials in {len(C)} chunk files -> {o.out}")


if __name__ == '__main__':
    main()
