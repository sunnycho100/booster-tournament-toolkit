"""Rubric review of one game for one team: detectors over the replay, plus the label detectors when the team's
decision labels are known. CPU only.

  btt behaviour review REPLAY_DIR --us TEAM --out OUT_DIR [--labels L.json | --adapter SPEC] [--labelmap MAP.json]

TEAM: home, away, a team name or an externalTeamId. Labels come from btt behaviour labels (or are made here from
--adapter); without them the three flip detectors are skipped. Writes OUT_DIR/<game>.md (counts per category, goals
against with their 10 s build-up, every flag with the better choice), OUT_DIR/<game>.json (the flags) and
OUT_DIR/<game>_clip.json (a btt replay clip spec of the goals against and the top flags). All positions in the flags
are in the team's frame: its goal at x -7. A flag "led to" a goal or near goal when one came within 10 s after it."""
import argparse, bisect, collections, json, math, os

from btt.replay.events import analyse
from btt.replay.io import clock_fn, load, side_of, yaw

from .labelmap import LabelMap

GX, PW = -7.0, 1.3                     # our goal line x and half goal width (our frame)
BOX_X, BOX_Y = -5.5, 2.5               # our box: x < -5.5, |y| < 2.5
WALK = 1.1                             # m/s forward walk
DA, DK = 0.335, 0.091                  # roll decel dv/dt = -(DA + DK v), fitted on 26k Arena rolls
SETPLAYS_OURS = ('throwIn', 'goalKick', 'cornerKick', 'directFreeKick', 'indirectFreeKick', 'kickOff')

CATS = collections.OrderedDict([
    ('goal_against', 'goal against'),
    ('near_goal', 'near goal against (shot on target or within 0.5 m of a post)'),
    ('slow_clear', 'slow or failed clear in our third'),
    ('loose_ball_box', 'slow or still ball near our box, nobody of ours on it over 1 s'),
    ('keeper_flip', 'keeper flips between clear and home (labels)'),
    ('aim_flip', 'attacker aim or shot label flips while lining up (labels)'),
    ('support_flip', 'support slot flips (labels)'),
    ('restart_lost', 'our restart lost within 5 s'),
    ('pass_dies', 'soft pass dies short, or passer leaves the dead ball'),
    ('receiver_late', 'rolling ball: we were nearer its rest point but they got there first'),
    ('no_poke', 'their shot with one of ours within poke range, no touch'),
    ('support_crowded', 'support on the side of their field robots'),
    ('keeper_off_line', 'keeper off the shot bisector at their shot'),
    ('own_box_restart', 'our field robot in our box on our own restart'),
    ('restart_deadline', 'our restart taken at the deadline (receiver not ready)'),
    ('fall', 'fall with contact'),
])
SEV = dict(goal_against=5, near_goal=3, keeper_off_line=2, no_poke=2, loose_ball_box=2, receiver_late=2, slow_clear=2,
           pass_dies=1, restart_lost=1, aim_flip=1, keeper_flip=1, support_flip=0, support_crowded=0, own_box_restart=1, restart_deadline=1, fall=0)


def dist(a, b): return math.hypot(a[0] - b[0], a[1] - b[1])
def wrapd(a): return (a + 180.0) % 360.0 - 180.0
def r2(p): return [round(p[0], 2), round(p[1], 2)]
def mmss(c): return f'{int(c // 60)}:{c % 60:04.1f}'


def roll_rest(v):
    """Distance and time for a ball rolling at v m/s to stop under dv/dt = -(DA + DK v)."""
    c = DA / DK
    T = math.log((v + c) / c) / DK
    return ((v + c) * (1 - math.exp(-DK * T))) / DK - c * T, T


class G:
    """Per-frame arrays in our frame. Built from a replay by build(); tests build it by hand."""
    def __init__(self, **kw):
        self.__dict__.update(kw)
    def i(self, t): return min(max(bisect.bisect_left(self.ts, t), 0), len(self.ts) - 1)
    def lab(self, name, t):
        return (self.L[self.i(t)] or {}).get(name) or ''
    def labs(self, t): return {n: self.lab(n, t) for n in self.ours}
    def clock(self, t): return self.clk[self.i(t)]
    def keeper(self, j): return min(self.ours, key=lambda n: dist(self.P[j][n], (GX, 0)))
    def their_keeper(self, j): return min(self.theirs, key=lambda n: dist(self.P[j][n], (-GX, 0)))
    def touch_between(self, t0, t1, who=None, robot=None):
        return [x for x in self.touches if t0 <= x[0] <= t1 and (who is None or x[1] == who) and (robot is None or x[2] == robot)]
    def next_touch(self, t, within=8.0):
        return next((x for x in self.touches if t < x[0] <= t + within), None)


def flag(g, cat, t, what, better, robots=(), **extra):
    return dict(cat=cat, t=round(t, 2), clock=mmss(g.clock(t)), what=what, better=better, robots=list(robots), labels=g.labs(t), **extra)


def build(D, team, labels=None, labelmap=None):
    """Load the replay, run btt replay events' analysis, and convert everything into our frame."""
    m, _ = load(D)
    us = side_of(m, team)
    them = 'away' if us == 'home' else 'home'
    R, F = analyse(D, us)
    a = 1.0 if us == 'home' else -1.0                                  # our attack direction (as events.analyse)
    clk = clock_fn(m, R['lag'])
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    et = [e['simTime'] + R['lag'] for e in ev]
    side = {r['name']: r['side'] for r in F[len(F) // 2]['robots']}
    num = {r['name']: str(r['playerNumber']) for r in F[len(F) // 2]['robots']}
    ours = sorted(n for n in side if side[n] == us); theirs = sorted(n for n in side if side[n] == them)
    ts, B, P, YW, UP, live, sp, ks, C = [], [], [], [], [], [], [], [], []
    for f in F:
        j = max(bisect.bisect_right(et, f['time']) - 1, 0)
        gm = ev[j].get('game') or {}
        ts.append(f['time']); C.append(clk(f['time']))
        b = f['ball']['position']; B.append((a * b[0], a * b[1]))
        P.append({r['name']: (a * r['basePosition'][0], a * r['basePosition'][1]) for r in f['robots']})
        YW.append({r['name']: math.degrees(yaw(r['baseQuaternion'])) + (0 if a > 0 else 180) for r in f['robots']})
        UP.append({r['name']: r.get('upDot', 1.0) for r in f['robots']})
        live.append(gm.get('state') == 'playing' and not gm.get('stopped'))
        sp.append(gm.get('setPlay') or 'noSetPlay')
        k = gm.get('kickingSide'); ks.append('us' if k == us else 'them' if k == them else None)
    V = [(0.0, 0.0)] * len(ts)
    for j in range(len(ts)):
        k = j
        while k + 1 < len(ts) and ts[k] - ts[j] < 0.2: k += 1
        dt = ts[k] - ts[j]
        if dt > 0.05: V[j] = ((B[k][0] - B[j][0]) / dt, (B[k][1] - B[j][1]) / dt)
    L = [None] * len(ts)
    if labels:
        rows = json.load(open(labels)) if isinstance(labels, str) else labels
        lc = [r[0] for r in rows]
        inv = {v: k for k, v in num.items() if k in ours}
        for j, c in enumerate(C):
            q = bisect.bisect_left(lc, c - 0.05)
            if q < len(rows) and abs(lc[q] - c) <= 0.3:
                L[j] = {inv[k]: v for k, v in rows[q][1].items() if k in inv}
                if L[j] and all(v in ('stopped', 'ready', 'set') for v in L[j].values()): live[j] = False
    W = lambda p: (a * p[0], a * p[1])
    shots = []
    for s in R['keeper_shots']:
        shots.append(dict(t=s['t'], shooter=s['shooter'], on_target=s['on_target'], line_y=a * s['line_y'] if s['line_y'] is not None else None,
                          goal=s.get('outcome') == 'goal', speed=s.get('speed')))
    goals = [dict(t=x['t'], by=x['by'], kick=x.get('scoring_kick')) for x in R['goals'] if x.get('kind') == 'goal']
    for gl, x in zip(goals, [x for x in R['goals'] if x.get('kind') == 'goal']):
        lt = [y for y in x.get('last_touches') or [] if y[1] == 'them']
        if gl['by'] == 'them' and not gl['kick'] and lt:                 # no scoring kick found: their last touch
            gl['kick'] = dict(robot=lt[-1][2], before_s=-lt[-1][0], speed=None, last_touch=True)
            j = min(max(bisect.bisect_left(ts, gl['t'] + lt[-1][0]), 0), len(ts) - 1)
            gl['kick']['from_'] = (a * B[j][0], a * B[j][1]); gl['kick']['dist'] = round(dist(B[j], (GX, 0)), 1)
    for gl in goals:
        if gl['by'] == 'them' and gl['kick'] and not any(abs(s['t'] - (gl['t'] - gl['kick']['before_s'])) < 0.6 for s in shots):
            shots.append(dict(t=gl['t'] - gl['kick']['before_s'], shooter=gl['kick']['robot'], on_target=True, line_y=None, goal=True,
                              speed=gl['kick'].get('speed')))
    for s in shots:
        if not s['goal']:
            s['goal'] = any(gl['by'] == 'them' and 0 < gl['t'] - s['t'] < 3.5 for gl in goals)
    return R, G(ts=ts, clk=C, B=B, V=V, P=P, YW=YW, UP=UP, live=live, sp=sp, ks=ks, L=L, ours=ours, theirs=theirs, a=a, us=us,
                 touches=[(x['t'], x['who'], x['robot']) for x in R['touches']], goals=goals, shots=sorted(shots, key=lambda s: s['t']),
                 clears=list(R['clears']), restarts=[dict(r, at_kick={k: W(v) for k, v in (r.get('at_kick') or {}).items()}) for r in R['restarts']],
                 passes=[dict(p, target_position=W(p['target_position'])) for p in R['passes']], labelled=bool(labels),
                 lm=labelmap or LabelMap())


# ---------------------------------------------------------------- detectors ---------------------------------------
def d_goals(g):
    out = []
    for gl in g.goals:
        if gl['by'] != 'them': continue
        k = gl['kick'] or {}
        fr = (g.a * k['from_'][0], g.a * k['from_'][1]) if k.get('from_') else None
        if not k:
            s = next((s for s in reversed(g.shots) if s['goal'] and 0 < gl['t'] - s['t'] < 3.5), None)
            if s:
                fr = g.B[g.i(s['t'])]
                k = dict(robot=s['shooter'], dist=round(dist(fr, (GX, 0)), 1), speed=s['speed'], before_s=round(gl['t'] - s['t'], 1))
        out.append(flag(g, 'goal_against', gl['t'], f"goal against: {k.get('robot', '?')} shot from {r2(fr) if fr else '?'} "
                        f"({k.get('dist', '?')} m, {k.get('speed', '?')} m/s, {k.get('before_s', '?')} s before the goal)",
                        'see the flags in its 10 s build-up', robots=[k.get('robot')] if k.get('robot') else []))
    for s in g.shots:
        if s['goal']: continue
        if s['on_target'] or (s['line_y'] is not None and abs(s['line_y']) <= PW + 0.5):
            j = g.i(s['t'])
            out.append(flag(g, 'near_goal', s['t'], f"their shot by {s['shooter']} from {r2(g.B[j])}, {s['speed']} m/s, line y {s['line_y']}"
                            f"{' on target' if s['on_target'] else ''}", 'see the flags in its 10 s build-up', robots=[s['shooter']]))
    return out


def d_slow_clear(g):
    out = []
    for c in g.clears:
        j = g.i(c['t']); b = g.B[j]
        if b[0] > GX + 7 / 3 + 0.3: continue
        failed = c['outcome'] in ('opponent', 'no contact, opponent first', 'no contact, reached ball, no kick')
        slow = c['on_ball_s'] > 1.5 or (c.get('session_to_contact_s') or 0) > 3.5
        if not (failed or slow): continue
        opp = min(g.theirs, key=lambda n: dist(g.P[j][n], b)); od = dist(g.P[j][opp], b)
        better = (f'clear at least 45 deg off the line to {opp} ({od:.1f} m from the ball)' if od < 1.0 else
                  'clear at once (under 1 s on the ball), upfield and away from opponents')
        out.append(flag(g, 'slow_clear', c['t'], f"{c['robot']} {'failed' if failed else 'slow'} clear at {r2(b)}: {c['on_ball_s']} s on the ball, "
                        f"turned {c['turn_deg']} deg, aim {c.get('aim')}, outcome {c['outcome']}", better, robots=[c['robot']]))
    return out


def d_loose_ball_box(g, min_s=1.0):
    out, start = [], None
    for j in range(len(g.ts) + 1):
        ok = False
        if j < len(g.ts) and g.live[j] and g.sp[j] == 'noSetPlay':
            b = g.B[j]
            if b[0] < BOX_X + 1.0 and abs(b[1]) < BOX_Y + 1.0 and math.hypot(*g.V[j]) < 0.5:
                ok = min(dist(g.P[j][n], b) for n in g.ours) > 0.6
        if ok and start is None: start = j
        if not ok and start is not None:
            if g.ts[j - 1] - g.ts[start] >= min_s:
                b = g.B[start]
                eta = {n: dist(g.P[start][n], b) / WALK for n in g.ours}
                best = min(eta, key=eta.get); opp = min(g.theirs, key=lambda n: dist(g.P[start][n], b))
                out.append(flag(g, 'loose_ball_box', g.ts[start], f"ball slow at {r2(b)} for {g.ts[j - 1] - g.ts[start]:.1f} s, nobody of ours within 0.6 m; "
                                f"ours {', '.join(f'{n} {dist(g.P[start][n], b):.1f} m' for n in g.ours)}; their {opp} {dist(g.P[start][opp], b):.1f} m",
                                f"{best} owns it (ETA {eta[best]:.1f} s vs their {dist(g.P[start][opp], b) / WALK:.1f} s) and clears upfield at once",
                                robots=[best], dur=round(g.ts[j - 1] - g.ts[start], 1)))
            start = None
    return out


def _runs(g, robot_fn, cls_fn, window, need, gap):
    """Flag times where a robot's label class changes `need` times within `window` s (live frames), one per `gap` s."""
    out, seq = [], collections.defaultdict(list)
    for j, t in enumerate(g.ts):
        if not g.live[j] or not g.L[j]: continue
        for n in robot_fn(j):
            c = cls_fn(g.L[j].get(n) or '')
            if c is None: continue
            s = seq[n]
            if not s or s[-1][1] != c: s.append((t, c))
    for n, s in seq.items():
        last = -1e9
        for q in range(need, len(s)):
            if s[q][0] - s[q - need][0] <= window and s[q - need][0] - last > gap:
                out.append((n, s[q - need][0], [c for _, c in s[q - need:q + 1]]))
                last = s[q - need][0]
    return out


def d_keeper_flip(g):
    def cls(lab):
        if g.lm.role(lab) != 'keeper': return None
        return 'home' if g.lm.kind(lab) == 'idle' else 'clear'
    return [flag(g, 'keeper_flip', t, f"keeper {n} flips {' > '.join(cs)} within 4 s", 'commit: one clear decision held until the ball is kicked or leaves the area',
                 robots=[n]) for n, t, cs in _runs(g, lambda j: [g.keeper(j)], cls, 4.0, 3, 6.0)]


def d_support_flip(g):
    cls = lambda lab: g.lm.name(lab) if g.lm.role(lab) == 'support' else None
    return [flag(g, 'support_flip', t, f"{n} support label flips {' > '.join(cs)} within 3 s",
                 'hold one support spot on the side away from their field robots, in a lane the carrier can pass to', robots=[n])
            for n, t, cs in _runs(g, lambda j: g.ours, cls, 3.0, 3, 5.0)]


def d_aim_flip(g):
    out = []
    def close(n, sess):
        if len(sess) < 2: return
        jumps = sum(1 for x, y in zip(sess, sess[1:]) if abs(wrapd(y[2] - x[2])) > 45 or x[1] != y[1])
        if jumps < 2: return
        aims = [round(s[2]) for s in sess[::max(1, len(sess) // 6)]]
        out.append(flag(g, 'aim_flip', sess[0][0], f"{n} lining up {sess[-1][0] - sess[0][0]:.1f} s: {jumps} aim jumps over 45 deg or label changes "
                        f"({', '.join(sorted({s[1] for s in sess}))}; aims {aims})", 'latch the choice and aim once the kick starts; if lining up takes '
                        'longer than their nearest needs to reach the ball, take the quickest legal touch', robots=[n]))
    for n in g.ours:
        sess = []
        for j, t in enumerate(g.ts):
            lab = (g.L[j] or {}).get(n) or '' if g.live[j] else ''
            k = g.lm.kick(lab)
            if not k or g.lm.role(lab) != 'attack' or dist(g.P[j][n], g.B[j]) > 1.2: continue
            if sess and t - sess[-1][0] > 0.3:
                close(n, sess); sess = []
            sess.append((t, g.lm.name(lab), wrapd(g.YW[j][n] + k[0])))
        close(n, sess)
    return out


def d_restart_lost(g):
    out = []
    for r in g.restarts:
        if r.get('who') != 'us' or not r.get('taken'): continue
        nt = r.get('next_other_touch') or r.get('next_touch') or {}
        if not (r.get('out5') == 'lost' or (nt.get('who') == 'them' and (nt.get('after') or 99) < 5)): continue
        b = r['at_kick'].get('ball') or (0, 0)
        better = {'throw in': 'outlet up and wide, a receiver spot scored against their real positions, a firmer pass',
                  'kickoff': 'carry, or a wide pass only if the receiver beats every opponent to the stop point',
                  'goal kick': 'pass to a receiver spot up and wide, the non-taker off the ball'}.get(r['kind'], 'pass only to a receiver who wins the race')
        out.append(flag(g, 'restart_lost', r['t'], f"our {r['kind']} at {r2(b)} by {r.get('taker')} (p{r.get('power')}, aim {r.get('aim')}, "
                        f"delay {r.get('delay')} s, option {r.get('option', '')}) lost: next touch {nt.get('robot')} after {nt.get('after')} s",
                        better, robots=[r.get('taker')]))
    return out


def _rest_after(g, t, within=4.0):
    j = g.i(t)
    while j < len(g.ts) and g.ts[j] - t < within:
        if math.hypot(*g.V[j]) < 0.25: return j
        j += 1
    return None


def d_pass_dies(g):
    out = []
    for p in g.passes:
        if p['who'] != 'us' or p.get('received'): continue
        jr = _rest_after(g, p['t'] + 0.3)
        if jr is None: continue
        nt = g.next_touch(g.ts[jr] - 0.2)
        if not nt or nt[1] != 'them': continue
        rest = g.B[jr]; tg = p['target_position']
        passer = p['robot']; j1 = g.i(g.ts[jr] + 1.0)
        d0, d1 = dist(g.P[jr][passer], rest), dist(g.P[j1][passer], g.B[j1])
        recv = p.get('target')
        dr = dist(g.P[jr][recv], rest) if recv in g.P[jr] else 9
        if (p['power'] or 9) <= 2.0 and dist(rest, tg) > 0.8:
            out.append(flag(g, 'pass_dies', p['t'], f"{passer} soft pass p{p['power']} to {recv} stopped at {r2(rest)}, {dist(rest, tg):.1f} m short of "
                            f"{r2(tg)}; {nt[2]} took it", 'pass power from a roll model, or the passer replays the dead ball', robots=[passer, recv]))
        if d0 < dr and d1 > d0 + 0.3 and d0 < 2.0:
            out.append(flag(g, 'pass_dies', g.ts[jr], f"pass by {passer} died at {r2(rest)}; {passer} {d0:.1f} m from it walked away ({d1:.1f} m after 1 s), "
                            f"receiver {recv} {dr:.1f} m; {nt[2]} took it", f'{passer} plays the still ball (it is nearer)', robots=[passer]))
    return out


def d_receiver_late(g):
    out = []
    for t, w, rb in g.touches:
        j = g.i(t + 0.3)
        if not g.live[j]: continue
        v = math.hypot(*g.V[j])
        if not 0.4 <= v <= 2.5: continue
        nt = g.next_touch(t + 0.1)
        if not nt or nt[1] != 'them' or nt[0] - t < 0.8: continue
        d, T = roll_rest(v)
        rest = (g.B[j][0] + g.V[j][0] / v * d, g.B[j][1] + g.V[j][1] / v * d)
        eo = {n: dist(g.P[j][n], rest) / WALK for n in g.ours}
        et = {n: dist(g.P[j][n], rest) / WALK for n in g.theirs}
        bo = min(eo, key=eo.get); bt = min(et, key=et.get)
        if abs(rest[0]) > 7.0 or abs(rest[1]) > 4.5 or nt[0] - t > T + 2.0: continue
        if eo[bo] < et[bt] - 0.3 and rest[0] < 3.0:
            out.append(flag(g, 'receiver_late', t, f"ball rolling {v:.1f} m/s after {w} {rb}'s touch, rest point {r2(rest)} in {T:.1f} s; "
                            f"our {bo} ETA {eo[bo]:.1f} s vs their {bt} {et[bt]:.1f} s; {nt[2]} got it after {nt[0] - t:.1f} s",
                            f'{bo} walks to the predicted rest point at once and arrives behind it facing the target', robots=[bo]))
    return out


def d_no_poke(g):
    out = []
    for s in g.shots:
        t = s['t']; j = g.i(t)
        if g.B[j][0] > 0: continue
        if g.touch_between(t - 1.2, t - 0.05, who='us'): continue
        near = collections.Counter()
        for q in range(g.i(t - 1.2), j):
            for n in g.ours:
                if dist(g.P[q][n], g.B[q]) < 0.8: near[n] += 1
        if not near: continue
        n, c = near.most_common(1)[0]
        if c < 3: continue
        out.append(flag(g, 'no_poke', t - 0.5, f"{s['shooter']} shot from {r2(g.B[j])} ({'goal' if s['goal'] else 'on target' if s['on_target'] else 'off'}); "
                        f"our {n} within 0.8 m of the ball for {c} frames before it, no touch", f'{n} pokes the ball away from their aim before the kick',
                        robots=[n]))
    return out


def d_support_crowded(g, min_s=4.0):
    out, start, poss, crowd = [], None, 0, 0
    for j in range(len(g.ts) + 1):
        ok = False
        if j < len(g.ts) and g.live[j]:
            lt = next((x for x in reversed(g.touches) if x[0] <= g.ts[j]), None)
            if lt and lt[1] == 'us':
                b = g.B[j]; k = g.keeper(j); tk = g.their_keeper(j)
                field = sorted((n for n in g.ours if n != k), key=lambda n: dist(g.P[j][n], b))
                tf = [g.P[j][n] for n in g.theirs if n != tk]
                if len(field) == 2 and tf:
                    poss += 1
                    sup = g.P[j][field[1]]; cy = sum(p[1] for p in tf) / len(tf)
                    ok = abs(cy - b[1]) > 0.7 and abs(sup[1] - b[1]) > 0.5 and (sup[1] - b[1]) * (cy - b[1]) > 0
                    crowd += ok
        if ok and start is None: start = j
        if not ok and start is not None:
            if g.ts[j - 1] - g.ts[start] >= min_s:
                k = g.keeper(start); b = g.B[start]
                sup = sorted((n for n in g.ours if n != k), key=lambda n: dist(g.P[start][n], b))[-1]
                out.append(flag(g, 'support_crowded', g.ts[start], f"{sup} supports on the crowded side for {g.ts[j - 1] - g.ts[start]:.1f} s "
                                f"(ball y {b[1]:.1f}, support y {g.P[start][sup][1]:.1f}, their field centroid on the same side)",
                                f'{sup} moves to the open side of the ball, in a passing lane', robots=[sup]))
            start = None
    g.support_share = round(100.0 * crowd / poss, 1) if poss else None
    return out


def mouth_cover(s, k, r=0.3):
    """Fraction of our goal mouth hidden by a keeper of radius r at k, seen from shot point s; and distance off the bisector."""
    a1 = math.atan2(-PW - s[1], GX - s[0]); a2 = math.atan2(PW - s[1], GX - s[0])
    lo, hi = sorted((a1, a2))
    if hi - lo > math.pi: lo, hi = hi, lo + 2 * math.pi
    dk = dist(s, k)
    if dk <= r: return 1.0, 0.0
    ak = math.atan2(k[1] - s[1], k[0] - s[0]); w = math.asin(r / dk)
    if ak < lo - 1: ak += 2 * math.pi
    cov = max(0.0, min(hi, ak + w) - max(lo, ak - w)) / (hi - lo) if k[0] < s[0] or s[0] <= GX + 0.3 else 0.0
    bis = (lo + hi) / 2
    off = abs(math.sin(ak - bis)) * dk
    return round(cov, 2), round(off, 2)


def d_keeper_off_line(g):
    out = []
    for s in g.shots:
        if not (s['on_target'] or s['goal']): continue
        j = g.i(s['t']); b = g.B[j]; k = g.keeper(j)
        cov, off = mouth_cover(b, g.P[j][k])
        if off > 0.3:
            out.append(flag(g, 'keeper_off_line', s['t'], f"their shot from {r2(b)} ({dist(b, (GX, 0)):.1f} m{', goal' if s['goal'] else ''}): keeper {k} at "
                            f"{r2(g.P[j][k])}, {off} m off the bisector, body covers {int(cov * 100)} percent of the mouth",
                            'keeper square to the goal line on the bisector, fixed 0.1 m deadband', robots=[k], cover=cov, off=off))
    return out


def d_own_box_restart(g):
    out, j, n = [], 0, len(g.ts)
    while j < n:
        if g.ks[j] == 'us' and g.sp[j] in SETPLAYS_OURS and g.sp[j] != 'kickOff':
            j0 = j
            while j < n and g.ks[j] == 'us' and g.sp[j] == g.sp[j0]: j += 1
            cnt = collections.Counter()
            for q in range(j0, j):
                b = g.B[q]; k = g.keeper(q); taker = min(g.ours, key=lambda x: dist(g.P[q][x], b))
                for x in g.ours:
                    p = g.P[q][x]
                    if x not in (k, taker) and p[0] < BOX_X and abs(p[1]) < BOX_Y: cnt[x] += 1
            if cnt:
                x, c = cnt.most_common(1)[0]
                if c >= 10:
                    out.append(flag(g, 'own_box_restart', g.ts[j0], f"our {g.sp[j0]} at {r2(g.B[j0])}: {x} stood in our box for {c} frames "
                                    f"while not taking it", f'{x} stages up and wide, out of our box', robots=[x]))
        else:
            j += 1
    return out


RESTART_DEADLINE_S = 9.0   # ponytail: the deadline is read from the delay alone; use your agent's wait labels if it has them


def d_restart_deadline(g):
    """Every restart of ours kicked after the wait ran out (the fallback kick), with what followed."""
    out = []
    for r in g.restarts:
        if r.get('who') != 'us' or not r.get('taken') or r.get('kind') not in ('throw in', 'goal kick', 'corner kick'): continue
        if (r.get('delay') or 0) < RESTART_DEADLINE_S: continue
        b, tgt = r['at_kick'].get('ball') or (0, 0), r.get('target')
        rd = round(dist(r['at_kick'][tgt], b), 2) if tgt in r['at_kick'] else None
        out.append(flag(g, 'restart_deadline', r['kick']['t'] if r.get('kick') else r['t'],
                        f"our {r['kind']} at {r2(b)} kicked after {r.get('delay')} s by {r.get('taker')} (p{r.get('power')}, aim {r.get('aim')}, "
                        f"intended {tgt or 'none'} at {rd} m): 5 s {r.get('out5')}, 10 s {r.get('out10')}",
                        'receiver staged in a spot scored against their positions before the deadline, kick once staged',
                        robots=[r.get('taker')]))
    return out


def d_falls(g):
    out, down = [], set()
    for j, t in enumerate(g.ts):
        for n, u in g.UP[j].items():
            if u < 0.5 and n not in down:
                down.add(n)
                q0 = g.i(t - 1.0)
                cont = min(((min(dist(g.P[q][n], g.P[q][o]) for q in range(q0, j + 1)), o) for o in g.P[j] if o != n), default=(9, None))
                if cont[0] < 0.55:
                    mine = n in g.ours; other_ours = cont[1] in g.ours
                    out.append(flag(g, 'fall', t, f"{'our' if mine else 'their'} {n} fell at {r2(g.P[j][n])}, in contact with "
                                    f"{'our' if other_ours else 'their'} {cont[1]} ({cont[0]:.2f} m)",
                                    'keep 0.6 m off a teammate on the ball' if mine and other_ours else 'avoid walking into a robot on the ball' if mine else '',
                                    robots=[n, cont[1]], ours=mine))
            elif u > 0.8:
                down.discard(n)
    return out


DETECTORS = (d_goals, d_slow_clear, d_loose_ball_box, d_keeper_flip, d_aim_flip, d_support_flip, d_restart_lost, d_pass_dies,
             d_receiver_late, d_no_poke, d_support_crowded, d_keeper_off_line, d_own_box_restart, d_restart_deadline, d_falls)


def run(g):
    flags = [f for d in DETECTORS for f in d(g)]
    big = [f for f in flags if f['cat'] in ('goal_against', 'near_goal')]
    for f in flags:
        f['led_to'] = None
        if f['cat'] in ('goal_against', 'near_goal'): continue
        for b in big:
            if 0 <= b['t'] - f['t'] <= 10.0 and not (f['cat'] == 'fall' and not f.get('ours')):
                f['led_to'] = 'goal' if b['cat'] == 'goal_against' else f['led_to'] or 'near'
    for b in big:
        b['build_up'] = [f"{f['clock']} {f['cat']}" for f in flags if f['cat'] not in ('goal_against', 'near_goal') and 0 <= b['t'] - f['t'] <= 10.0
                         and not (f['cat'] == 'fall' and not f.get('ours'))]
    for f in flags:
        f['score'] = SEV[f['cat']] + (3 if f['led_to'] == 'goal' else 1 if f['led_to'] == 'near' else 0)
    return sorted(flags, key=lambda f: f['t'])


def fmt_labels(lab): return '; '.join(f'{k[-1]} {v}' for k, v in sorted(lab.items()) if v) or 'n/a'


def report(R, g, flags, game):
    cnt = collections.Counter(f['cat'] for f in flags if not (f['cat'] == 'fall' and not f.get('ours')))
    L = [f"# {game}: {R['team']} {R['score'][0]}-{R['score'][1]} {R['opponent']}", '',
         f"Measured side {g.us}, its goal drawn at x -7. Labels: {'yes, open loop' if g.labelled else 'none (label detectors skipped)'}. "
         'Generated by btt behaviour review.', '',
         '| category | count | led to goal | led to near goal |', '|---|---|---|---|']
    for c, name in CATS.items():
        if c in ('goal_against', 'near_goal'):
            L.append(f'| {name} | {cnt[c]} | | |'); continue
        fs = [f for f in flags if f['cat'] == c and not (c == 'fall' and not f.get('ours'))]
        L.append(f"| {name} | {len(fs)} | {sum(f['led_to'] == 'goal' for f in fs)} | {sum(f['led_to'] == 'near' for f in fs)} |")
    if getattr(g, 'support_share', None) is not None:
        L.append(f'\nSupport on the crowded side: {g.support_share} percent of our possession frames.')
    L += ['', '## Goals against', '']
    for f in flags:
        if f['cat'] == 'goal_against':
            L.append(f"- **{f['clock']}** {f['what']}. Build-up: {', '.join(f['build_up']) or 'nothing flagged'}. Labels: {fmt_labels(f['labels'])}")
    L += ['', '## Flags', '', '| time | category | what happened | our labels | better choice | led to |', '|---|---|---|---|---|---|']
    for f in flags:
        if f['cat'] == 'goal_against' or (f['cat'] == 'fall' and not f.get('ours')): continue
        L.append(f"| {f['clock']} | {f['cat']} | {f['what']} | {fmt_labels(f['labels'])} | {f['better']} | {f['led_to'] or ''} |")
    theirs = [f for f in flags if f['cat'] == 'fall' and not f.get('ours')]
    if theirs:
        L += ['', f"Their falls with contact: {len(theirs)} ({', '.join(f['clock'] for f in theirs)})."]
    return '\n'.join(L) + '\n'


def clip_spec(D, R, g, flags, game, labels_path=None):
    """Goals against (10 s build-up) and the top five other flags, for btt replay clip."""
    spec, used = [], []
    rest = sorted([f for f in flags if f['cat'] != 'goal_against' and not (f['cat'] == 'fall' and not f.get('ours'))], key=lambda f: -f['score'])[:5]
    for f in [f for f in flags if f['cat'] == 'goal_against'] + rest:
        c = g.clock(f['t'])
        a, b = (c - 10, c + 1.5) if f['cat'] == 'goal_against' else (c - 4, c + 3)
        if any(x <= c <= y for x, y in used): continue
        used.append((a, b))
        spec.append(dict(replay=os.path.abspath(D), us=g.us, lag=R['lag'], start=max(0, a), end=b, title=f"{game} {f['clock']} {f['cat']}",
                         caption=f"{f['what']}\nBetter: {f['better']}", labels=labels_path))
    return spec


def review_one(D, team, out, labels=None, adapter=None, labelmap=None):
    D = os.path.abspath(D.rstrip('/')); game = os.path.basename(D)
    os.makedirs(out, exist_ok=True)
    if labels is None and adapter:
        from .adapter import load_adapter
        from .labels import label_rows
        labels = os.path.join(out, f'{game}_labels.json')
        json.dump(label_rows(load_adapter(adapter), D, team), open(labels, 'w'), ensure_ascii=False)
    R, g = build(D, team, labels, LabelMap(labelmap))
    flags = run(g)
    json.dump(dict(game=game, team=R['team'], side=g.us, score=R['score'], opponent=R['opponent'], minutes=round(max(g.clk) / 60, 2),
                   support_share=getattr(g, 'support_share', None), labelled=g.labelled, flags=flags),
              open(os.path.join(out, game + '.json'), 'w'), ensure_ascii=False, indent=0)
    json.dump(clip_spec(D, R, g, flags, game, labels and os.path.abspath(labels)), open(os.path.join(out, game + '_clip.json'), 'w'), indent=1)
    open(os.path.join(out, game + '.md'), 'w').write(report(R, g, flags, game))
    return game, flags


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt behaviour review', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('replay'); ap.add_argument('--us', required=True); ap.add_argument('--out', required=True)
    ap.add_argument('--labels'); ap.add_argument('--adapter'); ap.add_argument('--labelmap')
    o = ap.parse_args(argv)
    game, flags = review_one(o.replay, o.us, o.out, o.labels, o.adapter, o.labelmap)
    print(game, len(flags), 'flags', dict(collections.Counter(f['cat'] for f in flags)), '->', o.out)


if __name__ == '__main__':
    main()
