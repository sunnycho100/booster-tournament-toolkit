"""A case suite of real moments from one team's games, each tagged with the behaviour expected there (CLEAR or PLAY).

  btt behaviour cases OUT.json REPLAY_DIR [REPLAY_DIR ...] --us TEAM

Kinds: goal_against, near_goal, slow_clear, loose_ball_box (review flags in or near the team's box) and own_goal_kick,
own_throw_in (its goal kicks, and its throw-ins in its own half; event = the kick). keeper_flip cases appear when
--labels gives the team's labels for a single replay. Each case carries the real state at the event and 5 s before it,
and the expected behaviour by this rule:
  CLEAR when the ball is dangerous: an opponent within 2.0 m of the ball, or an opponent reaching it within 1.0 s of
        our nearest robot, or their last touch left it in our goal area, or it is in our goal area with an opponent
        within 3.0 m (goals against and near goals are always CLEAR)
  PLAY  otherwise (our restart or a safe ball near our box): first touch ours and possession kept, no blind clear
All positions are in the team's frame (its goal at x -7). CPU only."""
import argparse
import bisect
import collections
import json
import os
import sys

from . import review as AR

WALK = 1.1                    # m/s, as the review
OPP_NEAR, OPP_GA, ETA_MARGIN = 2.0, 3.0, 1.0
LEAD_S = 5.0
KINDS = {'goal_against', 'near_goal', 'slow_clear', 'loose_ball_box', 'keeper_flip'}


def in_ga(p): return p[0] < -6.0 and abs(p[1]) < 2.0
def near_box(p): return p[0] < AR.BOX_X + 1.5 and abs(p[1]) < AR.BOX_Y + 1.5


def danger(g, j, restart=False):
    """The CLEAR test at frame j; returns (bool, reason)."""
    b = g.B[j]
    do = min(AR.dist(g.P[j][n], b) for n in g.theirs if n in g.P[j])
    du = min(AR.dist(g.P[j][n], b) for n in g.ours if n in g.P[j])
    last = [x for x in g.touches if x[0] <= g.ts[j]]
    if do < OPP_NEAR: return True, f'opponent {do:.1f} m from the ball'
    if (do - du) / WALK < ETA_MARGIN: return True, f'opponent reaches it within {(do - du) / WALK:.1f} s of us'
    if not restart and in_ga(b) and last and last[-1][1] == 'them': return True, 'their last touch, ball in our goal area'
    if in_ga(b) and do < OPP_GA: return True, f'ball in our goal area, opponent {do:.1f} m'
    return False, f'safe: opponent {do:.1f} m, ours {du:.1f} m'


def snap(g, j):
    return dict(t=round(g.ts[j], 2), clock=AR.mmss(g.clk[j]), ball=AR.r2(g.B[j]), ball_v=[round(v, 2) for v in g.V[j]],
                robots={n: AR.r2(g.P[j][n]) for n in g.P[j]}, yaw={n: round(g.YW[j][n]) for n in g.YW[j]})


def cases_for(D, team, labels=None):
    R, g = AR.build(D, team, labels)
    flags = [f for d in AR.DETECTORS for f in d(g)]
    ev = []
    for f in flags:
        if f['cat'] not in KINDS: continue
        j = min(bisect.bisect_left(g.ts, f['t']), len(g.ts) - 1)
        if f['cat'] != 'goal_against' and not near_box(g.B[j]): continue
        ev.append((f['t'], f['cat'], f['what']))
    for r in g.restarts:
        if r.get('who') == 'us' and r.get('kind') == 'goal kick' and r.get('taken'):
            ev.append((r['t'] + (r.get('delay') or 0), 'own_goal_kick', f"our goal kick, out5 {r.get('out5')}"))
        if r.get('who') == 'us' and r.get('kind') == 'throw in' and r.get('taken'):
            j = min(bisect.bisect_left(g.ts, r['t']), len(g.ts) - 1)
            if g.B[j][0] < 0: ev.append((r['t'] + (r.get('delay') or 0), 'own_throw_in', f"our throw-in, out5 {r.get('out5')}"))
    out, seen = [], []
    game = os.path.basename(os.path.abspath(D))
    for t, kind, what in sorted(ev):
        if any(abs(t - s) < 2.0 and k == kind for s, k in seen): continue   # one case per moment and kind
        seen.append((t, kind))
        j = min(bisect.bisect_left(g.ts, t), len(g.ts) - 1)
        j0 = max(bisect.bisect_left(g.ts, t - LEAD_S), 0)
        dz, why = danger(g, j, restart=kind in ('own_goal_kick', 'own_throw_in'))
        exp = 'PLAY' if kind in ('own_goal_kick', 'own_throw_in') and not dz else 'CLEAR' if dz or kind in ('goal_against', 'near_goal') else 'PLAY'
        out.append(dict(id=f"{game}_{kind}_{int(g.ts[j])}", game=game, replay=os.path.abspath(D), our_side=g.us, kind=kind, what=what,
                        event=snap(g, j), start=snap(g, j0), expected=exp, why=why,
                        window=[round(g.clk[j0], 2), round(g.clk[min(bisect.bisect_left(g.ts, t + 3.0), len(g.ts) - 1)], 2)]))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt behaviour cases', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('replays', nargs='+')
    ap.add_argument('--us', required=True, help='home, away, team name or externalTeamId')
    ap.add_argument('--labels', help='labels of the team in the one replay given (adds keeper_flip cases)')
    o = ap.parse_args(argv)
    allc = []
    for D in o.replays:
        try:
            allc += cases_for(D, o.us, o.labels if len(o.replays) == 1 else None)
        except Exception as e:
            print('skip', D, type(e).__name__, e, file=sys.stderr)
    json.dump(allc, open(o.out, 'w'), indent=1)
    print(len(allc), 'cases', dict(collections.Counter((c['kind'], c['expected']) for c in allc)), '->', o.out)


if __name__ == '__main__':
    main()
