"""Open-loop case check: what each agent decides on the real frames of every case, from 5 s before the event.

  btt behaviour check CASES.json OUT_PREFIX NAME=ADAPTER [NAME=ADAPTER ...] [--labelmap MAP.json] [--procs 1]

ADAPTER: example, framework:DIR or MODULE:CLASS. Each agent plays every case's game once (all case windows together);
then each case is graded on the robot whose decision counts (ours nearest the ball, or an acting one of ours within
1 m of that distance):
  CLEAR case  lead_s = seconds before the event at which that robot holds a clear or play label (bigger is earlier,
              None = never in the window); goalward = a held kick whose line crosses our goal mouth (|y| < 1.6 at x -7)
              pass: lead_s >= 0 and not goalward
  PLAY case   play_ok = from the event to 3 s after it, that robot plays the ball (play label) and never clears
  flicker     label changes of that robot from 2 s before to 3 s after the event (decision flips)
Writes OUT_PREFIX.json (rows per case and agent) and OUT_PREFIX.md (pass counts by kind and agent, then every case
where a later agent fails and the first passes). CPU only.

Open loop decides nothing on its own: it checks the decision in the real situation, not what happens next. A change can
pass more cases here and lose more in play; confirm with closed-loop trials (btt injector) before shipping it."""
import argparse
import bisect
import collections
import json
import math
from concurrent.futures import ProcessPoolExecutor

from btt.replay.io import load

from . import review as AR
from .adapter import load_adapter
from .labelmap import LabelMap
from .labels import label_rows

ON_BALL_M = 1.0


def to_mouth(b, deg, half=1.6):
    """True if a kick from ball b along deg (our frame, our goal at x -7) crosses our goal line within |y| < half."""
    dx, dy = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if dx >= -1e-6: return False
    return abs(b[1] + (-7.0 - b[0]) / dx * dy) < half


def run_game(args):
    """Labels of one agent on one replay inside the case windows, each row extended with the robot that matters."""
    spec, replay, side, wins = args
    rows = label_rows(load_adapter(spec), replay, side, wins)
    _, g = AR.build(replay, side)
    _, F = load(replay)
    num = {r['name']: str(r['playerNumber']) for r in F[len(F) // 2]['robots']}
    order = sorted(range(len(g.clk)), key=lambda j: g.clk[j]); ck = [g.clk[j] for j in order]
    for r in rows:
        if 'err' in r[1]: continue
        j = order[min(bisect.bisect_left(ck, r[0]), len(ck) - 1)]
        near = min(g.ours, key=lambda n: AR.dist(g.P[j][n], g.B[j]))
        r += [num[near], g.B[j], g.YW[j][near],          # yaw: the label's kick angle is body-relative
              {num[n]: [round(AR.dist(g.P[j][n], g.B[j]), 2), round(g.YW[j][n], 1)] for n in g.ours}]
    return rows


def grade(case, rows, lm=None):
    lm = lm or LabelMap()
    te = _clock(case['event']['clock']); t0, t1 = case['window']
    R = [r for r in rows if t0 - 0.05 <= r[0] <= t1 + 0.05 and 'err' not in r[1]]
    if not R: return dict(id=case['id'], missing=True)
    def on_ball(r):
        if len(r) <= 5: return r[1].get(r[2], 'stopped'), r[4] if len(r) > 4 else 0.0
        d = r[5]; dn = d[r[2]][0]
        act = [p for p, v in r[1].items() if p in d and lm.kind(v) != 'idle' and d[p][0] <= dn + ON_BALL_M]
        p = min(act, key=lambda q: d[q][0]) if act else r[2]
        return r[1].get(p, 'stopped'), d[p][1]
    seq = [(r[0], on_ball(r)[0], r[3] if len(r) > 3 else (0.0, 0.0), on_ball(r)[1]) for r in R]
    goalward, flick, prev, since = False, 0, None, None
    for c, v, b, yw in seq:
        name = lm.name(v)
        if te - 2.0 <= c <= te + 3.0 and prev is not None and name != prev: flick += 1
        prev = name
        if lm.kind(v) == 'idle': since = None; continue
        since = c if since is None else since
        k = lm.kick(v)
        if k and c - since >= 0.3 and to_mouth(b, k[0] + yw): goalward = True
    k = max([i for i, x in enumerate(seq) if x[0] <= te] or [0])
    if lm.kind(seq[k][1]) != 'idle':
        i = k
        while i > 0 and lm.kind(seq[i - 1][1]) != 'idle': i -= 1
        first = seq[i][0]
    else:
        first = next((c for c, v, _, _ in seq[k:] if c <= te + 2.0 and lm.kind(v) != 'idle'), None)
    after = [v for c, v, _, _ in seq if te <= c <= te + 3.0]
    play_ok = any(lm.kind(v) == 'play' for v in after) and not any(lm.kind(v) == 'clear' for v in after)
    return dict(id=case['id'], kind=case['kind'], expected=case['expected'], lead_s=None if first is None else round(te - first, 2),
                goalward=goalward, flicker=flick, play_ok=play_ok)


def _clock(s):
    if isinstance(s, (int, float)): return float(s)
    m, x = s.split(':'); return int(m) * 60 + float(x)


def passed(r):
    if r.get('missing'): return None
    if r['expected'] == 'CLEAR': return r['lead_s'] is not None and r['lead_s'] >= 0 and not r['goalward']
    return r['play_ok']


def check(cases, agents, labelmap=None, procs=1):
    lm = LabelMap(labelmap)
    by_game = collections.defaultdict(list)
    for c in cases: by_game[(c['replay'], c['our_side'])].append(c)
    jobs = [(n, s, g, cs) for n, s in agents for g, cs in by_game.items()]
    args = [(s, g[0], g[1], [tuple(c['window']) for c in cs]) for n, s, g, cs in jobs]
    if procs > 1:
        with ProcessPoolExecutor(procs) as ex:
            outs = list(ex.map(run_game, args))
    else:
        outs = [run_game(a) for a in args]
    res = collections.defaultdict(dict)
    for (n, s, g, cs), rows in zip(jobs, outs):
        for c in cs: res[c['id']][n] = grade(c, rows, lm)
    return res


def markdown(res, names, n_cases):
    L = [f'# Open-loop case check ({n_cases} cases, agents {", ".join(names)})', '',
         'Pass: CLEAR case = the robot on the ball holds a clear or play label at or before the event, not aimed at our goal; '
         'PLAY case = from the event to 3 s after, it plays the ball and never clears. Open loop on the real frames.', '',
         '| kind | expected | n | ' + ' | '.join(f'{n} pass | {n} median lead s | {n} goalward | {n} flicker' for n in names) + ' |',
         '|---|---|---|' + '---|' * (4 * len(names))]
    groups = collections.defaultdict(list)
    for cid, d in res.items():
        r0 = d[names[0]]
        if r0.get('missing'): continue
        groups[(r0['kind'], r0['expected'])].append(d)
    for (k, e), ds in sorted(groups.items()):
        cells = []
        for n in names:
            rs = [d[n] for d in ds if not d[n].get('missing')]
            ok = [passed(r) for r in rs]
            leads = sorted(r['lead_s'] for r in rs if r.get('lead_s') is not None)
            cells += [f'{sum(ok)}/{len(ok)}', f'{leads[len(leads) // 2]:.1f}' if leads else '-',
                      str(sum(r['goalward'] for r in rs)), f'{sum(r["flicker"] for r in rs) / max(len(rs), 1):.1f}']
        L.append(f'| {k} | {e} | {len(ds)} | ' + ' | '.join(cells) + ' |')
    L += ['', f'## Cases where a later agent fails and {names[0]} passes', '', '| case | expected | ' + ' | '.join(names) + ' |',
          '|---|---|' + '---|' * len(names)]
    for cid, d in sorted(res.items()):
        if passed(d[names[0]]) and any(passed(d[n]) is False for n in names[1:]):
            L.append(f'| {cid} | {d[names[0]]["expected"]} | ' + ' | '.join(
                f"{'pass' if passed(d[n]) else 'FAIL'} lead {d[n].get('lead_s')} gw {d[n].get('goalward')}" for n in names) + ' |')
    return L, len(groups)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt behaviour check', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cases'); ap.add_argument('prefix'); ap.add_argument('agents', nargs='+', help='NAME=ADAPTER')
    ap.add_argument('--labelmap'); ap.add_argument('--procs', type=int, default=1); ap.add_argument('--games', default='')
    o = ap.parse_args(argv)
    cases = [c for c in json.load(open(o.cases)) if o.games in c['game']]
    agents = [a.split('=', 1) for a in o.agents]
    res = check(cases, agents, o.labelmap, o.procs)
    json.dump(res, open(o.prefix + '.json', 'w'), indent=1)
    L, ng = markdown(res, [n for n, _ in agents], len(cases))
    open(o.prefix + '.md', 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L[:ng + 6]))


if __name__ == '__main__':
    main()
