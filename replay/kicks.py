"""Kick sessions of both teams with contact, intent and outcome, from one replay (used by btt replay events).

Each kick command session gets a contact check (the ball's velocity jumps with the kicker in reach, or the referee logs
its touch), an intent (shot, pass, clearance, other, from the aim at contact) and an outcome (teammate, opponent, goal,
out, loose). Also: two of the measured team kicking the same ball near its goal, and balls it lost without a kick."""
import bisect
import collections
import math
import os

from .io import lagfit, load, sessions, wrap, yaw

JUMP, MINV, REACH, TAIL = 0.8, 0.8, 0.6, 0.6   # contact: ball velocity change and speed (m/s), kicker reach (m), late contact (s)
GAP = 0.5                      # s, one robot's kick sessions closer than this are one attempt
AIM = 20.0                     # deg, aim tolerance for shot and pass intent
WIN, WIN_SHOT, COST = 4.0, 6.0, 15.0   # s, outcome windows (shots roll longer) and the cost look-ahead
THIRD = 7.0 / 3
POST = 1.3


def deg(a): return abs(math.degrees(wrap(a)))
def hyp(a, b): return math.hypot(a[0] - b[0], a[1] - b[1])


def intent(b, aim, power, mates, sgn):
    """Kick intent from ball position b, world aim (rad), power, teammates {name: xy}, attack sign. Returns (intent, target)."""
    gx = 7.0 * sgn
    dist = math.hypot(gx - b[0], b[1])
    c = math.atan2(-b[1], gx - b[0])
    hw = deg(math.atan2(POST - b[1], gx - b[0]) - math.atan2(-POST - b[1], gx - b[0])) / 2
    shot_err = max(0.0, deg(aim - c) - hw)        # degrees outside the goal mouth
    pe, tgt = min(((deg(aim - math.atan2(p[1] - b[1], p[0] - b[0])), n) for n, p in mates.items() if 0.8 < hyp(p, b) < 12),
                  default=(180.0, None))
    # ponytail: power 3 and below from beyond 3 m is a dribble push, not a shot, even when it points at the goal
    if dist <= 12 and shot_err <= AIM and shot_err <= pe and (power >= 4 or dist < 3): return 'shot', None
    if pe <= AIM: return 'pass', tgt
    if b[0] * sgn < -THIRD: return 'clearance', None
    return 'other', None


def cmd_at(f, nm):
    """(world aim, power) of robot nm's active kick command in frame f, or None."""
    pos = {r['name']: r for r in f['robots']}
    for rc in (f.get('commandIntents') or {}).get('robots', []):
        k = rc.get('kick') or {}
        if rc['robot_name'] == nm and k.get('active') and nm in pos:
            return wrap(yaw(pos[nm]['baseQuaternion']) + k['direction']), round(k['power'])
    return None


def merged(F):
    """sessions() with one robot's sessions less than GAP apart joined into one attempt."""
    out, last = [], {}
    for k in sessions(F):
        p = last.get(k['robot'])
        if p and k['t'] - p['t_end'] <= GAP: p.update(t_end=k['t_end'], power=k['power'], fdir=k['fdir'], bx=k['bx'], by=k['by'])
        else: out.append(k); last[k['robot']] = k
    return out


def match(D, us='home'):
    """Kick sessions, restarts, doubles and lost balls of replay D, measured for side us (home attacks +x)."""
    m, F = load(D)
    them = 'away' if us == 'home' else 'home'
    sgn = {'home': 1.0, 'away': -1.0}
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    T = [e for e in ev if e['type'] == 'ball_touch' and (e.get('actor') or {}).get('side')]
    OFF = lagfit(F, T)
    ts = [f['time'] for f in F]
    B = [tuple(f['ball']['position'][:2]) for f in F]
    P = [{r['name']: tuple(r['basePosition'][:2]) for r in f['robots']} for f in F]
    side = {r['name']: r['side'] for r in F[len(F) // 2]['robots']}
    V = [(0.0, 0.0)] + [((B[j][0] - B[j - 1][0]) / (ts[j] - ts[j - 1]), (B[j][1] - B[j - 1][1]) / (ts[j] - ts[j - 1])) if ts[j] > ts[j - 1] else (0.0, 0.0)
                        for j in range(1, len(F))]
    et = [e['simTime'] + OFF for e in ev]
    G = []
    for t in ts:
        i = bisect.bisect_right(et, t) - 1
        G.append(ev[i] if i >= 0 else ev[0])
    live = [(g.get('game') or {}).get('state') == 'playing' and not (g.get('game') or {}).get('stopped') for g in G]
    def idx(t): return min(max(bisect.bisect_left(ts, t), 0), len(ts) - 1)
    def clock(j):
        g = G[j]; rem = (g.get('timing') or {}).get('timeRemaining', 600.0) - ((ts[j] - g['simTime'] - OFF) if live[j] else 0)
        r = max(0, round(600 - rem)); return f'{r // 60}:{r % 60:02d}'
    # keeper per side: the robot most often nearest its own goal
    keeper = {}
    for s in ('home', 'away'):
        gx = -7.0 * sgn[s]
        keeper[s] = collections.Counter(min((n for n in P[j] if side.get(n) == s), key=lambda n: hyp(P[j][n], (gx, 0)))
                                        for j in range(0, len(F), 10)).most_common(1)[0][0]
    marks = []
    for e, t in zip(ev, et):
        a = e.get('actor') or {}; o = e.get('outcome') or {}
        if e['type'] == 'ball_touch' and a.get('side'): marks.append((t, 'touch', a['side'], a.get('robotName')))
        elif e['type'] == 'goal': marks.append((t, 'goal', a.get('side'), None))
        elif e['type'] == 'goal_disallowed_indirect': marks.append((t, 'disallowed', o.get('awardedSide'), None))
        elif e['type'] in ('throw_in_setup', 'goal_kick_setup', 'corner_kick_setup'):
            marks.append((t, 'out', a.get('side'), e['type'].replace('_setup', '')))
        elif e['type'] in ('dropped_ball', 'global_game_stuck'): marks.append((t, 'stuck', None, None))
    # frame touches: the referee logs a touch only when the touching side changes, so passes and teammate touches come from
    # the ball itself: a velocity jump (onset frame only) with the nearest robot in reach, kept only for the side the
    # referee says touched last before it (a real side change would be in the referee log)
    rt = [(mk[0], mk[2]) for mk in marks if mk[1] == 'touch']; rtt = [x[0] for x in rt]
    for j in range(2, len(F)):
        if not (live[j] and live[j - 1]) or hyp(V[j], V[j - 1]) <= JUMP or math.hypot(*V[j]) <= MINV or hyp(V[j - 1], V[j - 2]) > JUMP:
            continue
        d, who = min((hyp(p, B[j - 1]), n) for n, p in P[j - 1].items())
        i = bisect.bisect_left(rtt, ts[j]) - 1
        if d <= REACH and i >= 0 and rt[i][1] == side[who]: marks.append((ts[j], 'touch', side[who], who, 'frame'))
    marks.sort(key=lambda x: x[0])
    mt = [x[0] for x in marks]
    def nxt(t0, t1, skip=None):
        for mk in marks[bisect.bisect_right(mt, t0):]:
            if mk[0] > t1: return None
            if not (mk[1] == 'touch' and mk[3] == skip): return mk
        return None

    K = []
    for k in merged(F):
        nm, sd = k['robot'], k['side']
        i0, i1 = idx(k['t']), idx(k['t_end'])
        j0 = next((j for j in range(i0, i1 + 1) if live[j]), None)
        if j0 is None: continue                              # whole session during a stoppage
        g0 = G[j0].get('game') or {}
        r = dict(match=os.path.basename(D.rstrip('/')), who='us' if sd == us else 'them', side=sd, robot=nm,
                 power=k['power'], t0=ts[j0], clock=clock(j0), keeper=nm == keeper[sd], d0=round(hyp(P[j0][nm], B[j0]), 1), b0=[round(x, 1) for x in B[j0]],
                 restart=g0.get('setPlay') if g0.get('setPlay') != 'noSetPlay' and g0.get('kickingSide') == sd else None)
        # contact: the kicker's last touch in the window (frame or referee); earlier touches are approach bumps or a scrum
        win = [mk for mk in marks[bisect.bisect_right(mt, ts[j0] - 0.1):bisect.bisect_right(mt, ts[i1] + TAIL)] if mk[1] == 'touch']
        hits = [mk[0] for mk in win if mk[3] == nm]
        other = next((mk[2] for mk in win if mk[3] != nm and (not hits or mk[0] < hits[0])), None)
        jc = min(max(idx(hits[-1]), j0 + 1), len(F) - 2) if hits else None
        r['t_end'] = ts[i1]
        if jc is None:
            c = cmd_at(F[i1], nm)
            r.update(contact=False, tc=None, b=B[i1], aim=c[0] if c else k['fdir'])
            mates = {n: p for n, p in P[i1].items() if side.get(n) == sd and n != nm}
            r['intent'], r['target'] = intent(B[i1], r['aim'], k['power'], mates, sgn[sd])
            dmin = min(hyp(P[j][nm], B[j]) for j in range(j0, i1 + 1))
            r['dmin'] = round(dmin, 2)
            r['outcome'] = 'no contact, ' + ('opponent first' if other and other != sd else 'teammate first' if other else
                                             'never reached ball' if dmin > 0.5 else 'reached ball, no kick')
            r['t1'] = ts[i1]
        else:
            c = next((c for c in (cmd_at(F[j], nm) for j in range(jc - 1, j0 - 2, -1)) if c), None) or (k['fdir'], k['power'])
            b = B[jc - 1]
            mates = {n: p for n, p in P[jc - 1].items() if side.get(n) == sd and n != nm}
            r.update(contact=True, tc=round(ts[jc] - ts[j0], 2), b=b, aim=c[0], power=c[1])
            r['intent'], r['target'] = intent(b, c[0], c[1], mates, sgn[sd])
            j2 = min(jc + 3, len(F) - 1); dt = ts[j2] - ts[jc - 1] or 0.4
            vx, vy = (B[j2][0] - b[0]) / dt, (B[j2][1] - b[1]) / dt
            r['speed'] = round(math.hypot(vx, vy), 1)
            r['dir_err'] = round(math.degrees(wrap(math.atan2(vy, vx) - c[0]))) if r['speed'] > 1 else None
            gx = 7.0 * sgn[sd]
            r['on_target'] = vx * sgn[sd] > 0 and abs(b[1] + vy * (gx - b[0]) / vx) <= POST
            r['dist'] = round(math.hypot(gx - b[0], b[1]), 1)
            t1 = ts[jc] + (WIN_SHOT if r['intent'] == 'shot' else WIN)
            mk = nxt(ts[jc] - 0.1, t1, skip=nm)
            r['t1'] = mk[0] if mk else t1
            r['dt_next'] = round(mk[0] - ts[jc], 2) if mk else None
            if mk is None: o = 'loose'
            elif mk[1] == 'goal': o = 'goal' if mk[2] == sd else 'goal against'
            elif mk[1] == 'disallowed': o = 'goal disallowed'
            elif mk[1] == 'out': o = f"out, {mk[3].replace('_', ' ')} {'won' if mk[2] == sd else 'lost'}"
            elif mk[1] == 'touch':
                o = 'teammate' if mk[2] == sd else 'opponent'
                r['next_robot'] = mk[3]; r['next_src'] = mk[4] if len(mk) > 4 else 'ref'
                if mk[2] != sd: r['by_keeper'] = mk[3] == keeper[mk[2]]
            else: o = 'stuck'
            r['outcome'] = o
        K.append(r)

    goals = {s: [mk[0] for mk in marks if mk[1] == 'goal' and mk[2] == s] for s in ('home', 'away')}
    shots = {s: [r['t0'] + r['tc'] for r in K if r['side'] == s and r['contact'] and r['intent'] == 'shot'] for s in ('home', 'away')}
    def within(lst, t): return any(t < x <= t + COST for x in lst)
    for r in K:
        te = r['t0'] + r['tc'] if r['contact'] else r['t0']   # contact time, or the start of a kick that never landed
        op = them if r['side'] == us else us
        r.update(ga15=within(goals[op], te), ts15=within(shots[op], te), te=te)
        r['b'] = [round(x, 1) for x in r['b']]; r['aim'] = round(math.degrees(r['aim']))
        x = r['b'][0] * sgn[r['side']]
        r['zone'] = 'own third' if x < -THIRD else 'att third' if x > THIRD else 'middle'

    ours = [r for r in K if r['side'] == us]
    dbl = []
    for i, a in enumerate(ours):
        if a['b0'][0] * sgn[us] >= -THIRD: continue
        cl = [b2 for b2 in ours[i + 1:] if b2['robot'] != a['robot'] and 0 <= b2['t0'] - a['t0'] < 2.0 and hyp(a['b0'], b2['b0']) < 1.2]
        if cl and not any(a['t0'] - d['t0'] < 2.0 and a['robot'] in d['robots'] for d in dbl[-1:]):
            t = max(x['t0'] for x in cl)
            mk = nxt(a['t0'], t + WIN)
            dbl.append(dict(clock=a['clock'], t0=a['t0'], robots=[a['robot']] + [x['robot'] for x in cl], restart=a['restart'],
                            b=a['b0'], next=mk and (mk[1], 'us' if mk[2] == us else 'them', mk[3]),
                            ga15=within(goals[them], t), ts15=within(shots[them], t)))
    windows = [(r['robot'], r['t0'] - 0.1, r['t_end'] + TAIL) for r in ours]
    tm = [mk for mk in marks if mk[1] in ('touch', 'goal', 'out')]
    lost = []
    for a, b2 in zip(tm, tm[1:]):
        if a[1] == b2[1] == 'touch' and a[2] == us and b2[2] == them and b2[0] - a[0] < 3.0 \
                and not any(nm == a[3] and lo <= a[0] <= hi for nm, lo, hi in windows):
            j = idx(a[0])
            lost.append(dict(clock=clock(j), t0=a[0], robot=a[3], b=[round(x, 1) for x in B[j]],
                             zone='our third' if B[j][0] * sgn[us] < -THIRD else 'their third' if B[j][0] * sgn[us] > THIRD else 'middle',
                             ga15=within(goals[them], a[0]), ts15=within(shots[them], a[0])))
    score = m['match']['score']
    return dict(match=os.path.basename(D.rstrip('/')), us=us, lag=OFF, score=(score[us], score[them]),
                keeper={'us': keeper[us], 'them': keeper[them]}, kicks=K, double=dbl, lost=lost, ga_times=goals[them])
