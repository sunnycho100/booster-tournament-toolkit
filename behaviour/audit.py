"""Per-robot state audit of one game: every robot's decision label each frame, checked for state errors.

  btt behaviour audit REPLAY_DIR --us TEAM LABELS.json OUT.md [--labelmap MAP.json]

LABELS.json: btt behaviour labels of the agent that played. Checks (team frame, its goal at x -7; CPU only):
  flicker      a robot's label changes 4 or more times within 2 s (decision state flipping)
  unfocused    the robot of ours nearest a loose ball (no one within 0.5 m), 0.4 to 1.5 m from it, with an off-ball label
               for over 1 s while an opponent is within 3 m
  drifting     a robot with an on-ball label whose distance to a slow ball (under 0.5 m/s) grows by over 0.5 m in 1.5 s
  lone_chase   two of ours within 2.5 m of a loose ball, only one with an on-ball label, and their robot touches next
  rolling      ball rolling over 0.6 m/s toward a robot of ours that moves to it: heading to the ball now or to its
               predicted rest point, and who touched first
Output: a table per check with game clock, robots and labels, plus each robot's share of time per label."""
import argparse
import bisect
import collections
import math
import os

from . import review as AR
from .labelmap import LabelMap


def rest_point(b, v):
    s = math.hypot(*v)
    if s < 0.05: return b
    d, _ = AR.roll_rest(s)
    return (b[0] + v[0] / s * d, b[1] + v[1] / s * d)


def audit(D, team, labels, labelmap=None):
    lm = LabelMap(labelmap)
    off_ball = lambda lab: lab is None or lm.off_ball(lab)
    short = lambda lab: lm.name(lab) or '-'
    R, g = AR.build(D, team, labels, lm)
    n = len(g.ts); out = collections.defaultdict(list)
    lab = lambda j, r: (g.L[j] or {}).get(r)
    nxt_touch = lambda t: next((x for x in g.touches if x[0] > t), None)
    for r in g.ours:
        ch = [g.ts[j] for j in range(1, n) if g.live[j] and short(lab(j, r)) != short(lab(j - 1, r)) and lab(j, r) and lab(j - 1, r)]
        last = -9
        for i in range(len(ch)):
            k = bisect.bisect_left(ch, ch[i] - 2.0)
            if i - k + 1 >= 4 and ch[i] - last > 3:
                j = bisect.bisect_left(g.ts, ch[i]); last = ch[i]
                seq = [short(lab(q, r)) for q in range(bisect.bisect_left(g.ts, ch[i] - 2), j + 1)]
                seq = [x for q, x in enumerate(seq) if q == 0 or x != seq[q - 1]]
                out['flicker'].append((g.clk[j], r, ' > '.join(seq[-6:]), f'ball {AR.r2(g.B[j])}'))
    since, dsince, last_lone = {}, {}, -9
    for j in range(n):
        if not g.live[j] or not g.L[j]: since.clear(); dsince.clear(); continue
        b, v = g.B[j], g.V[j]
        dist = {r: AR.dist(g.P[j][r], b) for r in g.ours + g.theirs}
        loose = min(dist.values()) > 0.5
        near = min(g.ours, key=lambda r: dist[r])
        do = min(dist[r] for r in g.theirs)
        if loose and 0.4 <= dist[near] <= 1.5 and off_ball(lab(j, near)) and do < 3.0:
            since.setdefault(near, (g.ts[j], j))
            t0, j0 = since[near] if since[near] != 'done' else (math.inf, j)
            if g.ts[j] - t0 >= 1.0:
                tn = nxt_touch(g.ts[j])
                out['unfocused'].append((g.clk[j0], near, f'{short(lab(j0, near))} at {dist[near]:.1f} m, opponent {do:.1f} m',
                                         f"next touch {tn[1] if tn else '-'}"))
                since[near] = 'done'
        else:
            since.pop(near, None)
        for r in g.ours:
            if not off_ball(lab(j, r)) and math.hypot(*v) < 0.5:
                dsince.setdefault(r, (g.ts[j], dist[r], j))
                t0, d0, j0 = dsince[r]
                if g.ts[j] - t0 >= 1.5:
                    if dist[r] - d0 > 0.5:
                        out['drifting'].append((g.clk[j0], r, short(lab(j0, r)), f'{d0:.1f} m to {dist[r]:.1f} m in 1.5 s'))
                    dsince[r] = (g.ts[j], dist[r], j)
            else:
                dsince.pop(r, None)
        close = [r for r in g.ours if dist[r] <= 2.5]
        if loose and len(close) >= 2 and g.ts[j] - last_lone > 4:
            eng = [r for r in close if not off_ball(lab(j, r))]
            tn = nxt_touch(g.ts[j])
            if len(eng) == 1 and tn and tn[1] == 'them' and tn[0] - g.ts[j] < 2.5:
                other = [r for r in close if r not in eng][0]
                out['lone_chase'].append((g.clk[j], f'{eng[0]} on it ({short(lab(j, eng[0]))}, {dist[eng[0]]:.1f} m)',
                                          f'{other} {short(lab(j, other))} at {dist[other]:.1f} m', f'their touch after {tn[0] - g.ts[j]:.1f} s, ball {AR.r2(b)}'))
                last_lone = g.ts[j]
    last = -9
    for j in range(1, n - 5):
        if not g.live[j] or g.ts[j] - last < 3: continue
        b, v = g.B[j], g.V[j]
        if math.hypot(*v) < 0.6: continue
        rp = rest_point(b, v)
        for r in g.ours:
            p0, p1 = g.P[j][r], g.P[min(j + 5, n - 1)][r]
            mv = (p1[0] - p0[0], p1[1] - p0[1]); m = math.hypot(*mv)
            if m < 0.15 or AR.dist(p0, b) > 4 or off_ball(lab(j, r)): continue
            ang = lambda q: abs(AR.wrapd(math.degrees(math.atan2(mv[1], mv[0]) - math.atan2(q[1] - p0[1], q[0] - p0[0]))))
            a_now, a_rest = ang(b), ang(rp)
            if abs(a_now - a_rest) < 15: continue                       # both directions alike: no signal
            tn = nxt_touch(g.ts[j])
            out['rolling'].append((g.clk[j], r, f'{short(lab(j, r))}: off ball-now {a_now:.0f} deg, off rest point {a_rest:.0f} deg',
                                   f"{'rest point' if a_rest < a_now else 'ball now'}; next touch {tn[1] if tn else '-'} ({tn[2] if tn else ''})"))
            last = g.ts[j]
            break
    tl = {r: collections.Counter(short(lab(j, r)) for j in range(n) if g.live[j] and g.L[j]) for r in g.ours}
    return R, g, out, tl


def markdown(D, R, out, tl):
    L = [f"# State audit: {os.path.basename(os.path.abspath(D))} ({R['score'][0]}-{R['score'][1]}, opponent {R['opponent']})", '',
         'Labels run open loop on the real frames. Clock is game clock m:ss.', '']
    heads = dict(flicker=('robot', 'labels in the last 2 s', 'where'), unfocused=('robot', 'state', 'outcome'),
                 drifting=('robot', 'label', 'distance'), lone_chase=('engaged', 'not engaged', 'outcome'),
                 rolling=('robot', 'heading', 'tracks, next touch'))
    for k in ('unfocused', 'lone_chase', 'drifting', 'flicker', 'rolling'):
        rows = out.get(k, [])
        L += [f'## {k} ({len(rows)})', '', '| clock | ' + ' | '.join(heads[k]) + ' |', '|---|' + '---|' * len(heads[k])]
        L += [f'| {AR.mmss(c)} | ' + ' | '.join(map(str, rest)) + ' |' for c, *rest in rows]
        L.append('')
    if out.get('rolling'):
        c = collections.Counter(x[3].split(';')[0] for x in out['rolling'])
        L.append(f"Rolling balls: robot heading to the rest point {c['rest point']}, to the ball now {c['ball now']}.")
    L += ['', '## Label time per robot (live frames)', '']
    for r, c in tl.items():
        tot = sum(c.values()) or 1
        L.append(f"- {r}: " + ', '.join(f'{k} {100 * v / tot:.0f}%' for k, v in c.most_common(8)))
    return '\n'.join(L) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt behaviour audit', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('replay'); ap.add_argument('labels'); ap.add_argument('out')
    ap.add_argument('--us', required=True); ap.add_argument('--labelmap')
    o = ap.parse_args(argv)
    R, g, out, tl = audit(o.replay, o.us, o.labels, o.labelmap)
    open(o.out, 'w').write(markdown(o.replay, R, out, tl))
    print(o.out, {k: len(v) for k, v in out.items()})


if __name__ == '__main__':
    main()
