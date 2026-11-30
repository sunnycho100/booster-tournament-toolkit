"""Deterministic game review (CPU only, reproducible) of one Arena replay for one team.

  btt replay events REPLAY_DIR --us TEAM --out OUT_DIR [--no-png]

TEAM is home, away, a team name or an externalTeamId from the manifest. Measures goals with build-up, every kick
session of both teams (contact, intent, outcome), passes with receiver and lane, restarts (kickoff option W wide tap,
T two-robot tap or C carry), ball ownership conflicts, clears in the team's own third, keeper shot-line intercepts
and support depth. Writes OUT_DIR/<game>.md, OUT_DIR/<game>.json and, unless --no-png, one top-down PNG per flagged
event in OUT_DIR/<game>_png/. Home attacks +x."""
import argparse, bisect, collections, json, math, os, statistics

from . import kicks as E
from .io import load, yaw

THIRD = 7.0 / 3
NEAR = 1.0          # m, two of ours this close to the ball is an ownership conflict
CONF_MIN = 0.5      # s, shortest conflict flagged for visual review
LANE = 0.6          # m, an opponent this close to the pass line blocks it
REACH = 0.5         # m, kicker within this of the ball counts as on the ball (clears)
SLOW_CLEAR, TURN = 1.5, 60.0   # s on the ball before a clear, degrees turned, flagged above these
SUP_X = 1.0         # m, default attacking window
SUP_WINDOWS = (0.0, 0.5, SUP_X, THIRD)
QLEN = 150.0        # s, one quarter of the 600 s clock
RESTARTS = {'throw_in_start': 'throw in', 'goal_kick_start': 'goal kick', 'corner_kick_start': 'corner kick'}


def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi
def dist(a, b): return math.hypot(a[0] - b[0], a[1] - b[1])
def fmt(c):
    minutes, centiseconds = divmod(round(c * 100), 6000)
    return f'{minutes}:{centiseconds / 100:05.2f}'
def r2(p): return [round(p[0], 2), round(p[1], 2)]


def seg_dist(p, a, b):
    """Distance from p to segment a-b and the projection fraction along it."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy or 1e-9
    u = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1]), u


def active_kick(frame, robot):
    return next((row['kick'] for row in (frame.get('commandIntents') or {}).get('robots', [])
                 if row['robot_name'] == robot and (row.get('kick') or {}).get('active')), None)


def ko_option(aim_deg, fwd):
    """Kickoff option from the taker's first kick aim (deg, world) and forward direction (rad): W wide tap (45 deg or
    more off forward), T two-robot tap (15 to 45), C carry (no kick, or straight on)."""
    if aim_deg is None: return 'C'
    off = abs(math.degrees(wrap(math.radians(aim_deg) - fwd)))
    return 'W' if off >= 45 else 'T' if off >= 15 else 'C'


def frame_touches(frames, times, balls, positions, sides, kicks, live):
    """Use ball impulses to distinguish a launch from an incidental referee touch."""
    velocities = [(0.0, 0.0)]
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        velocities.append(tuple((x - y) / dt for x, y in zip(balls[i], balls[i - 1]))
                          if 0 < dt <= 0.3 else (0.0, 0.0))
    touches, launches = [], {}
    for i in range(2, len(times) - 1):
        t = times[i]
        if not live[i] or not live[i - 1] or not 0 < t - times[i - 1] <= 0.3:
            continue
        velocity = velocities[i]
        impulse = tuple(x - y for x, y in zip(velocity, velocities[i - 1]))
        if math.hypot(*velocity) < 0.65 or math.hypot(*impulse) < 0.65:
            continue
        if touches and t - touches[-1][0] < 0.23:
            continue
        ball = balls[i - 1]
        heading = math.atan2(impulse[1], impulse[0])
        near = {n: dist(p, ball) for n, p in positions[i - 1].items() if dist(p, ball) <= E.REACH}
        if not near:
            continue
        ranked = []
        commands = {c['robot_name']: c['kick'] for c in (frames[i - 1].get('commandIntents') or {}).get('robots', [])
                    if (c.get('kick') or {}).get('active')}
        for k in kicks:
            name = k['robot']
            if name not in near or name not in commands or not k['t0'] <= t <= k['t_end'] + E.TAIL:
                continue
            aim, _ = E.cmd_at(frames[i - 1], name)
            error = abs(wrap(heading - aim))
            if error <= math.radians(75):
                ranked.append((near[name] + 0.45 * error, name, k['t0'], aim, commands[name]['power'], k))
        if ranked:
            _, name, _, aim, power, kick = min(ranked, key=lambda row: row[:3])
            strength = math.hypot(*impulse)
            old = launches.get(id(kick))
            if old is None or strength > old[0]:
                launches[id(kick)] = (strength, i, aim, power)
        else:
            name = min(near, key=lambda n: (near[n], n))
        touches.append((t, sides[name], name))
    return touches, launches


def analyse(D, team):
    m, F = load(D)
    if len(F) < 3:
        raise ValueError(f'{D}: too few replay frames')
    teams = m['match']['teams']
    from .io import side_of
    us = side_of(m, team)
    them = 'away' if us == 'home' else 'home'
    R = E.match(D, us)
    OFF, keeper = R['lag'], R['keeper']
    sgn = {'home': 1.0, 'away': -1.0}
    a = sgn[us]                                                   # our attack direction along x
    ts = [f['time'] for f in F]
    B = [tuple(f['ball']['position'][:2]) for f in F]
    P = [{r['name']: tuple(r['basePosition'][:2]) for r in f['robots']} for f in F]
    YW = [{r['name']: yaw(r['baseQuaternion']) for r in f['robots']} for f in F]
    side = {r['name']: r['side'] for r in F[len(F) // 2]['robots']}
    ours = sorted(n for n in side if side[n] == us)
    # A role swap can leave the game-wide keeper upfield. Use the closest available
    # player to our goal for frame measurements and keep the game-wide identity in metadata.
    keeper_at = [min((n for n in ours if n in pos), key=lambda n: dist(pos[n], (-7 * a, 0)), default=None)
                 for pos in P]
    def idx(t): return min(max(bisect.bisect_left(ts, t), 0), len(ts) - 1)
    def who(s): return 'us' if s == us else 'them' if s == them else None

    # game state and clock per frame from the referee snapshots (event simTime + OFF = frame time)
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    et = [e['simTime'] + OFF for e in ev]
    referee_times = [e['simTime'] for e in ev]
    gi = [bisect.bisect_right(et, t) - 1 for t in ts]
    def game(j): return (ev[max(gi[j], 0)].get('game') or {})
    live = [game(j).get('state') == 'playing' and not game(j).get('stopped') for j in range(len(F))]
    def clock(t):
        i = max(bisect.bisect_right(referee_times, t) - 1, 0)
        state = ev[i].get('game') or {}
        rem = (ev[i].get('timing') or {}).get('timeRemaining', 600.0)
        running = not state.get('stopped') and (state.get('state') == 'playing' or
                                                state.get('state') in ('ready', 'set') and rem < 600)
        if running:
            rem -= t - referee_times[i]
        return max(0.0, 600.0 - rem)
    def stamp(t, event=None):
        c = clock(t) if event is None else 600.0 - event['timing']['timeRemaining']
        return dict(t=round(t, 3), clock=fmt(c), q=min(4, int(c // QLEN) + 1))

    K = R['kicks']
    physical, launches = frame_touches(F, ts, B, P, side, K, live)
    for k in K:
        launch = launches.get(id(k))
        k['contact_source'] = 'events' if k['contact'] else None
        if launch:
            _, j, aim, power = launch
            b = B[j - 1]
            mates = {n: p for n, p in P[j - 1].items() if side[n] == k['side'] and n != k['robot']}
            intent, target = E.intent(b, aim, power, mates, sgn[k['side']])
            k.update(te=ts[j], tc=ts[j] - k['t0'], b=r2(b), aim=round(math.degrees(aim), 1), power=power,
                     contact=True, contact_source='launch', intent=intent, target=target,
                     dist=round(dist(b, (7 * sgn[k['side']], 0)), 1),
                     zone='own third' if b[0] * sgn[k['side']] < -THIRD else
                     'att third' if b[0] * sgn[k['side']] > THIRD else 'middle')
            end = min(j + 2, len(F) - 1)
            k['speed'] = round(dist(B[j], B[end]) / (ts[end] - ts[j]), 1) if ts[end] > ts[j] else None
        elif k['contact'] and any(abs(ts[hit[1]] - k['te']) <= 0.16 and other['robot'] != k['robot']
                                  for other in K if (hit := launches.get(id(other)))):
            k.update(te=k['t0'], tc=None, contact=False, contact_source=None, speed=None)
        cmd_index = launch[1] - 1 if launch else idx(k['te']) - 1 if k['contact'] else idx(k['t_end'])
        for j in range(cmd_index, idx(k['t0']) - 1, -1):
            command = active_kick(F[j], k['robot'])
            if command:
                k['direction_rad'] = command['direction']
                if not launch:
                    k['aim'] = round(math.degrees(wrap(YW[j][k['robot']] + command['direction'])), 1)
                    k['power'] = command['power']
                break
    K.sort(key=lambda k: (k['te'], k['robot']))
    physical_times = [x[0] for x in physical]
    touches = list(physical)
    observed = [(t, e['actor']['side'], e['actor'].get('robotName')) for e, t in zip(ev, et)
                if e['type'] == 'ball_touch' and (e.get('actor') or {}).get('side')]
    observed += [(k['te'], k['side'], k['robot']) for k in K if k['contact'] and k['contact_source'] == 'events']
    for t, sd, robot in observed:
        near = physical[bisect.bisect_left(physical_times, t - 0.65):bisect.bisect_right(physical_times, t + 0.65)]
        if not any(x[2] == robot or abs(x[0] - t) <= 0.18 for x in near):
            touches.append((t, sd, robot))
    T = []
    for touch in sorted(set(touches), key=lambda x: (x[0], x[1], x[2] or '')):
        if T and touch[2] == T[-1][2] and touch[0] - T[-1][0] <= 0.18:
            continue
        T.append(touch)
    tt = [x[0] for x in T]
    def last_touch(t): i = bisect.bisect_right(tt, t) - 1; return T[i] if i >= 0 else None
    def next_touch(t0, t1, skip=None):
        lo, hi = bisect.bisect_right(tt, t0), bisect.bisect_right(tt, t1)
        return next((touch for touch in T[lo:hi] if touch[2] != skip), None)
    stops = [(t, e['type'], (e.get('actor') or {}).get('side'), e) for e, t in zip(ev, et)
             if e['type'] in ('goal', 'dropped_ball', 'global_game_stuck', 'match_finished')
             or e['type'].startswith('goal_disallowed') or e['type'].endswith('_setup')]
    def first_stop(t0, t1):
        return next((s for s in stops if t0 < s[0] <= t1), None)
    def snap(t):
        j = idx(t)
        return dict(ball=r2(B[j]), **{n: r2(p) for n, p in sorted(P[j].items())})

    def outcome(t0, t1, sd):
        """What happened between t0 and t1 for side sd: a goal or a stoppage first, else who touched last."""
        stop = first_stop(t0, t1)
        if stop:
            _, ty, s, _ = stop
            if ty == 'goal': return 'goal for' if s == sd else 'goal against'
            if ty.startswith('goal_disallowed'): return 'goal disallowed'
            if ty.endswith('_setup'):
                return f"out, {ty[:-6].replace('_', ' ')} {'won' if s == sd else 'lost'}"
            return ty.replace('_', ' ')
        if t1 > ts[-1]:
            return 'replay coverage ended'
        lt = last_touch(t1)
        return 'none' if lt is None or lt[0] < t0 else 'kept' if lt[1] == sd else 'lost'

    missing = [seg['path'] for seg in m.get('segments', []) if not os.path.isfile(os.path.join(D, seg['path']))]
    out = dict(game=os.path.basename(D.rstrip('/')), us=us, team=teams[us].get('teamName'), opponent=teams[them].get('teamName'),
               score=list(R['score']), lag=OFF, keeper=keeper, flags=[],
               coverage=dict(frames=len(F), first_frame=stamp(ts[0]), last_frame=stamp(ts[-1]), missing_segments=missing))
    flag = out['flags'].append

    # 1. goals with build-up
    G = []
    for k in K:
        if not k['contact']:
            if not k['outcome'].startswith('no contact'):
                k['outcome'] = 'no contact, competing kick launched the ball'
            continue
        launch = idx(k['te'] - 0.001)
        later = min(launch + 2, len(F) - 1)
        dx, dy = (B[later][axis] - B[launch][axis] for axis in (0, 1))
        gx = 7 * sgn[k['side']]
        goal_y = B[launch][1] + dy * (gx - B[launch][0]) / dx if dx * sgn[k['side']] > .06 else None
        k['launch_direction'] = round(math.degrees(math.atan2(dy, dx)), 1) if dx or dy else None
        k['goal_line_y'] = round(goal_y, 2) if goal_y is not None else None
        k['projected_on_target'] = goal_y is not None and abs(goal_y) <= E.POST
        opponents = [(dist(pos, B[launch]), n) for n, pos in P[launch].items() if side[n] != k['side']]
        k['nearest_opponent'] = min(opponents, default=None)
        limit = k['te'] + 10
        stop = first_stop(k['te'], limit)
        nt = next_touch(k['te'] + 0.18, stop[0] if stop else limit)
        k['next_robot'] = nt[2] if nt else None
        k['dt_next'] = round(nt[0] - k['te'], 2) if nt else None
        k['outcome'] = ('self touch' if nt[2] == k['robot'] else 'teammate' if nt[1] == k['side'] else 'opponent') if nt else (
            'goal' if stop and stop[1] == 'goal' and stop[2] == k['side'] else
            outcome(k['te'], limit, k['side']) if stop else 'loose')

    for t, ty, s, event in stops:
        if ty != 'goal' and not ty.startswith('goal_disallowed'): continue
        lt = [x for x in T if t - 15 <= x[0] < t][-4:]
        if s is None and ty.startswith('goal_disallowed'):
            awarded = (event.get('outcome') or {}).get('awardedSide')
            s = {'home': 'away', 'away': 'home'}.get(awarded)
        lower = max((x[0] for x in stops if x[0] < t), default=t - 15)
        hits = [k for k in K if k['side'] == s and k['contact'] and max(lower, t - 10) < k['te'] <= t + 0.15]
        last_attack = hits[-1] if hits else None
        sk = hits[-1:] if lt and last_attack and lt[-1][2] == last_attack['robot'] and abs(lt[-1][0] - last_attack['te']) <= 0.65 else []
        g = dict(stamp(t, event), kind=ty, by=who(s), score=event.get('score'),
                 last_touches=[[round(x[0] - t, 1), who(x[1]), x[2]] for x in lt],
                 last_toucher=[who(lt[-1][1]), lt[-1][2]] if lt else None,
                 last_attack_kick=last_attack and dict(stamp(last_attack['te']), robot=last_attack['robot']),
                 scoring_kick=dict(robot=sk[0]['robot'], power=sk[0]['power'], from_=sk[0]['b'], dist=sk[0].get('dist'),
                                   speed=sk[0].get('speed'), restart=sk[0]['restart'],
                                   before_s=round(t - sk[0]['te'], 1)) if sk else None,
                 at_minus10=snap(t - 10), at_kick=snap(sk[0]['te']) if sk else None)
        G.append(g)
        flag(dict(stamp(t, event), what=f"goal {'for' if s == us else 'against'}" if ty == 'goal' else ty.replace('_', ' '),
                  t_snap=sk[0]['te'] if sk else t - 1))
    out['goals'] = G
    out['touches'] = [dict(stamp(t), who=who(sd), robot=name) for t, sd, name in T]

    # 2. kick sessions (both sides)
    out['kicks'] = [dict(stamp(k['te']), who=k['who'], robot=k['robot'], keeper=k['keeper'], power=k['power'], aim=k['aim'],
                         start=stamp(k['t0']), end=stamp(k['t_end']), time_to_contact=k['tc'],
                         direction_rad=k.get('direction_rad'),
                         contact=k['contact'], contact_source=k['contact_source'], intent=k['intent'], target=k['target'], outcome=k['outcome'], ball=k['b'],
                         speed=k.get('speed'), launch_direction=k.get('launch_direction'),
                         goal_line_y=k.get('goal_line_y'), projected_on_target=k.get('projected_on_target'),
                         nearest_opponent=k.get('nearest_opponent'), zone=k['zone'], restart=k['restart'],
                         next_robot=k.get('next_robot'))
                    for k in K]

    # 3. passes: receiver, time to receive, intercepted, lane blocked by an opponent at the kick
    PS = []
    for k in K:
        if not (k['contact'] and k['intent'] == 'pass' and k['target']): continue
        j = idx(k['te'] - 0.05); b = B[j]; tg = P[j].get(k['target'])
        if tg is None: continue
        opp = [(seg_dist(p, b, tg), n) for n, p in P[j].items() if side.get(n) != k['side']]
        blk = min(((d, n) for (d, u), n in opp if 0 < u < 1 or dist(P[j][n], tg) <= LANE),
                  default=(math.inf, None))
        p = dict(stamp(k['te']), who=k['who'], robot=k['robot'], target=k['target'], power=k['power'],
                 target_position=r2(tg), length=round(dist(b, tg), 1),
                 receiver=k.get('next_robot') if k['outcome'] == 'teammate' else None,
                 received=k['outcome'] == 'teammate' and k.get('next_robot') == k['target'],
                 t_receive=k.get('dt_next') if k['outcome'] == 'teammate' else None,
                 intercepted=k['outcome'] == 'opponent', outcome=k['outcome'], restart=k['restart'],
                 lane_blocked_by=blk[1] if blk[0] <= LANE else None,
                 lane_gap=round(blk[0], 2) if blk[1] is not None else None)
        PS.append(p)
        if p['who'] == 'us' and (p['intercepted'] or p['lane_blocked_by']):
            flag(dict(stamp(k['te']), what=f"pass {k['robot']}->{k['target']} " + ('intercepted' if p['intercepted'] else 'lane blocked'), t_snap=k['te']))
    out['passes'] = PS
    pass_by_kick = {(p['t'], p['robot']): p for p in PS}

    # 4. restarts: kickoffs (set -> playing) and the referee's *_start events
    RS, prev = [], None
    for e, t in zip(ev, et):
        g = e.get('game') or {}
        kind, sd = None, None
        if e['type'] in RESTARTS: kind, sd = RESTARTS[e['type']], (e.get('actor') or {}).get('side')
        elif e['type'] == 'state_changed' and g.get('state') == 'playing' and prev == 'set': kind, sd = 'kickoff', g.get('kickingSide')
        if e['type'] == 'state_changed' or g.get('state'): prev = g.get('state', prev)
        if kind: RS.append((t, kind, sd, e))
    releases = [e['simTime'] for e in ev if e['type'] == 'ball_free']
    REST = []
    for i, (t, kind, sd, event) in enumerate(RS):
        tn = RS[i + 1][0] if i + 1 < len(RS) else t + 30
        play = (event.get('game') or {}).get('setPlay')
        end_event = next((e for e in ev if e['simTime'] > event['simTime']
                          and (e.get('outcome') or {}).get('fromSetPlay') == play), None)
        limit = min(tn, t + 46, end_event['simTime'] if end_event else tn)
        stop = first_stop(t, limit)
        if stop:
            limit = stop[0]
        ft = next((x for x in T[bisect.bisect_left(tt, t):bisect.bisect_right(tt, limit)]
                   if x[1] == sd), None)
        release = next((x for x in releases if t < x <= limit), None)
        if ft is None and release is not None:
            j = idx(release + OFF)
            taker = min((n for n in P[j] if side[n] == sd), key=lambda n: dist(P[j][n], B[j]), default=None)
            if taker is not None:
                ft = (ts[j], sd, taker)
        kk = next((k for k in K if ft and k['robot'] == ft[2] and k['contact'] and
                   t <= k['te'] <= limit and abs(k['te'] - ft[0]) <= 0.3), None)
        tk = kk['te'] if kk else ft[0] if ft else None
        r = dict(stamp(t, event), kind=kind, who=who(sd), taken=tk is not None)
        if tk is None:
            REST.append(r)
            continue
        taker = kk['robot'] if kk else ft[2]
        stop = first_stop(tk, tk + 10)
        touch_limit = stop[0] if stop else tk + 10
        nt = next_touch(tk + 0.18, touch_limit)
        other_touch = next_touch(tk + 0.18, touch_limit, skip=taker)
        def touch_detail(touch):
            return touch and dict(stamp(touch[0]), robot=touch[2], who=who(touch[1]), after=round(touch[0] - tk, 2))
        before = ts[max(idx(tk - 0.001) - 1, 0)]
        passing = pass_by_kick.get((round(tk, 3), taker))
        r.update(kick=stamp(tk), delay=round(tk - event['simTime'], 2), taker=taker, at_kick=snap(before),
                 power=kk['power'] if kk else None, aim=kk['aim'] if kk else None,
                 intent=kk['intent'] if kk else 'touch', target=kk['target'] if kk else None,
                 next_touch=touch_detail(nt), next_other_touch=touch_detail(other_touch),
                 lane_blocked_by=passing and passing['lane_blocked_by'], lane_gap=passing and passing['lane_gap'],
                 out5=outcome(tk, tk + 5, sd), out10=outcome(tk, tk + 10, sd))
        if kind == 'kickoff' and sd == us:
            r['option'] = ko_option(r['aim'], 0.0 if a > 0 else math.pi)
        REST.append(r)
        if sd == us and (r['out10'] in ('lost', 'goal against') or r['out10'].endswith('lost')):
            flag(dict(stamp(tk), what=f"our {kind} lost within 10 s ({r['out10']})", t_snap=tk))
    out['restarts'] = REST

    # 5. ownership conflicts: two of ours within NEAR of the ball in live play
    CF, cur = [], None
    for j in range(len(F)):
        near = sorted(n for n in ours if n in P[j] and dist(P[j][n], B[j]) <= NEAR) if live[j] else []
        if len(near) >= 2:
            if cur and ts[j] - cur['t1'] <= 0.3: cur['t1'] = ts[j]; cur['robots'] |= set(near)
            else: cur = dict(t0=ts[j], t1=ts[j], robots=set(near), ball=B[j]); CF.append(cur)
        else:
            cur = None
    CONF = []
    for c in CF:
        nt = next_touch(c['t1'], c['t1'] + 5)
        x = c['ball'][0] * a
        r = dict(stamp(c['t0']), end=stamp(c['t1']), duration=round(c['t1'] - c['t0'], 2),
                 robots=sorted(c['robots']), keeper=keeper_at[idx(c['t0'])] in c['robots'],
                 ball=r2(c['ball']), zone='our third' if x < -THIRD else 'their third' if x > THIRD else 'middle',
                 next_touch=nt and [who(nt[1]), nt[2]])
        CONF.append(r)
        if r['duration'] >= CONF_MIN and (r['keeper'] or r['zone'] == 'our third'):
            flag(dict(stamp(c['t0']), what=f"ownership conflict {'+'.join(r['robots'])} ({r['zone']})", t_snap=c['t0'] + 0.3))
    out['conflicts'] = CONF

    # Defensive-third attempts, including failures to make contact and kicks aimed at teammates.
    CL = []
    for k in K:
        if k['side'] != us or k['zone'] != 'own third': continue
        te = k['te'] if k['contact'] else k['t_end']
        je = idx(te)
        nm = k['robot']
        j = je
        while (j > 0 and live[j - 1] and ts[j] - ts[j - 1] <= 0.3
               and nm in P[j - 1] and dist(P[j - 1][nm], B[j - 1]) <= REACH):
            j -= 1
        on = te - ts[j] if j < je else 0.0
        turn = abs(math.degrees(wrap(YW[je][nm] - YW[j][nm]))) if nm in YW[je] and nm in YW[j] else None
        start = min(j, idx(k['t0']))
        turned = sum(abs(math.degrees(wrap(YW[i][nm] - YW[i - 1][nm])))
                     for i in range(start + 1, je + 1) if nm in YW[i] and nm in YW[i - 1])
        r = dict(stamp(k['te']), robot=nm, keeper=k['keeper'], contact=k['contact'], on_ball_s=round(on, 2),
                 turn_deg=round(turn) if turn is not None else None, total_turn_deg=round(turned), turned_first=turned > TURN,
                 session_start=stamp(k['t0']), session_to_contact_s=k['tc'], intent=k['intent'],
                 power=k['power'], aim=k['aim'], outcome=k['outcome'])
        CL.append(r)
        if on > SLOW_CLEAR or r['turned_first'] or not k['contact']:
            flag(dict(stamp(te), what=f"clear attempt by {nm}, {r['on_ball_s']} s on ball, turned {r['total_turn_deg']} deg, {k['outcome']}", t_snap=te))
    out['clears'] = CL

    # 7. keeper shot-line intercepts: their shots at our goal, keeper offset from the line at the strike and at arrival
    KP = []
    for k in K:
        if k['side'] != them or not k['contact']: continue
        j0 = idx(k['te'] - 0.001)
        gk = keeper_at[j0]
        j1 = min(j0 + 2, len(F) - 1)
        dt = ts[j1] - ts[j0]
        if dt <= 0:
            continue
        vx, vy = (B[j1][0] - B[j0][0]) / dt, (B[j1][1] - B[j0][1]) / dt
        if gk not in P[j0] or vx * a >= -0.3: continue           # not travelling toward our goal
        kp = P[j0][gk]; b = B[j0]
        fl = (kp[0] - b[0]) / vx
        if not 0 <= fl <= 6:
            continue
        y_line = b[1] + vy * fl
        goal_y = b[1] + vy * (-7 * a - b[0]) / vx
        on_target = abs(goal_y) <= E.POST
        if k['intent'] != 'shot' and not on_target:
            continue
        stop = first_stop(ts[j0], ts[j0] + 6)
        touch = next_touch(ts[j0] + 0.18, stop[0] if stop else ts[j0] + 6)
        until = min(stop[0] if stop else ts[j0] + 6, touch[0] + 0.12 if touch else math.inf)
        arrival = None
        for j in range(j0 + 1, bisect.bisect_right(ts, until)):
            g0, g1 = P[j - 1].get(gk), P[j].get(gk)
            if g0 is None or g1 is None:
                continue
            ahead, behind = (B[j - 1][0] - g0[0]) * a, (B[j][0] - g1[0]) * a
            if ahead >= 0 > behind:
                u = ahead / (ahead - behind)
                y = B[j - 1][1] + u * (B[j][1] - B[j - 1][1])
                gy = g0[1] + u * (g1[1] - g0[1])
                z0, z1 = F[j - 1]['ball']['position'][2], F[j]['ball']['position'][2]
                arrival = dict(stamp(ts[j - 1] + u * (ts[j] - ts[j - 1])), y=round(y, 2), height=round(z0 + u * (z1 - z0), 2),
                               gap=round(abs(y - gy), 2), moved=round(abs(gy - kp[1]), 2))
                break
        keeper_touch = bool(touch and touch[2] == gk)
        saved = on_target and keeper_touch and k['outcome'] != 'goal'
        r = dict(stamp(k['te']), shooter=k['robot'], keeper=gk, power=k['power'], speed=k.get('speed'), on_target=on_target,
                 keeper_start=r2(kp), line_y=round(y_line, 2), gap_start=round(abs(y_line - kp[1]), 2), flight_s=round(fl, 2),
                 keeper_moved=arrival and arrival['moved'], gap_arrival=arrival and arrival['gap'], arrival=arrival,
                 keeper_touch=keeper_touch, saved=saved, outcome=k['outcome'])
        KP.append(r)
        if on_target and arrival and arrival['gap'] > 0.3 and not saved:
            flag(dict(stamp(k['te']), what=f"keeper missed shot line by {r['gap_arrival']} m", t_snap=arrival['t']))
    out['keeper_shots'] = KP

    # 8. support depth when we attack: off-ball field robot behind halfway while the ball is past SUP_X in their half
    cnt = collections.defaultdict(lambda: [0, 0, 0, 0])
    depth = collections.defaultdict(list)
    for j in range(len(F)):
        bx = B[j][0] * a
        if not live[j] or game(j).get('setPlay', 'noSetPlay') != 'noSetPlay' or bx <= 0: continue
        field = [n for n in ours if n != keeper_at[j] and n in P[j]]
        if len(field) < 2: continue
        sup = max(field, key=lambda n: dist(P[j][n], B[j]))
        deep = P[j][sup][0] * a < 0.0
        lt = last_touch(ts[j]); mine = lt is not None and lt[1] == us
        quarter = stamp(ts[j])['q']
        if bx > SUP_X:
            for q in (0, quarter):
                depth[q].append(bx - P[j][sup][0] * a)
        for threshold in SUP_WINDOWS:
            if bx > threshold:
                for q in (0, quarter):
                    c = cnt[threshold, q]
                    c[0] += 1; c[1] += deep; c[2] += mine; c[3] += deep and mine
    def sup(c): return dict(frames=c[0], deep=c[1], deep_pct=round(100 * c[1] / c[0], 1) if c[0] else None, frames_our_ball=c[2],
                            deep_our_ball=c[3], deep_pct_our_ball=round(100 * c[3] / c[2], 1) if c[2] else None)
    def depth_summary(q):
        sample = depth[q]
        return dict(sup(cnt[SUP_X, q]), median_behind_ball_m=round(statistics.median(sample), 2) if sample else None)
    out['support'] = dict(depth_summary(0), by_quarter={q: depth_summary(q) for q in (1, 2, 3, 4)},
                          windows={str(threshold): {q: sup(cnt[threshold, q]) for q in (1, 2, 3, 4)}
                                   for threshold in SUP_WINDOWS})
    out['kick_summary'] = summary(K)
    return out, F


def summary(K):
    S = {}
    for w in ('us', 'them'):
        ks = [k for k in K if k['who'] == w]
        con = [k for k in ks if k['contact']]
        S[w] = dict(sessions=len(ks), contact=len(con), whiffs=len(ks) - len(con),
                    by_intent={i: dict(collections.Counter(k['outcome'] for k in ks if k['intent'] == i)) for i in ('shot', 'pass', 'clearance', 'other')},
                    by_robot={n: dict(sessions=sum(k['robot'] == n for k in ks), contact=sum(k['robot'] == n for k in con))
                              for n in sorted({k['robot'] for k in ks})})
    return S


def snapshots(R, F, folder):
    """One top-down PNG per flagged event (us red, them blue, 2 s trails)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .draw import field
    os.makedirs(folder, exist_ok=True)
    ts = [f['time'] for f in F]
    side = {r['name']: r['side'] for r in F[len(F) // 2]['robots']}
    keys = [(1 if side[n] == R['us'] else 2, n) for n in sorted(side)]
    for i, fl in enumerate(R['flags']):
        j = min(max(bisect.bisect_left(ts, fl['t_snap']), 0), len(F) - 1)
        fr = [dict(ball=tuple(f['ball']['position'][:2]),
                   rob=[(1 if r['side'] == R['us'] else 2, r['name'], r['basePosition'][0], r['basePosition'][1], yaw(r['baseQuaternion']),
                         '', True) for r in f['robots'] if r['name'] in side]) for f in F[max(0, j - 30):j + 1]]
        fig = plt.figure(figsize=(9.6, 6.4), dpi=80)
        fig.patch.set_facecolor('#1f1f1f')
        _, draw = field(fig, [0.0, 0.0, 1.0, 0.92], keys)
        draw(fr, len(fr) - 1)
        fig.text(0.01, 0.97, f"{R['game']}  {fl['clock']}  {fl['what']}", color='white', fontsize=11, va='top')
        fl['png'] = f"{i:03d}_{fl['clock'].replace(':', 'm').replace('.', 's')}.png"
        fig.savefig(os.path.join(folder, fl['png']), facecolor=fig.get_facecolor())
        plt.close(fig)


def table(rows, cols):
    if not rows: return '(none)\n'
    s = '| ' + ' | '.join(c for c, _ in cols) + ' |\n|' + '---|' * len(cols) + '\n'
    for r in rows: s += '| ' + ' | '.join(str(f(r)) for _, f in cols) + ' |\n'
    return s


def markdown(R, png_dir):
    L = [f"# {R['game']}: {R['team']} ({R['us']}) vs {R['opponent']}, {R['score'][0]}-{R['score'][1]}", '',
         f"Generated by btt replay events (CPU only). Event lag {R['lag']} s. Keepers: ours {R['keeper']['us']}, theirs {R['keeper']['them']}.", '']
    coverage = R['coverage']
    if coverage['missing_segments']:
        L += [f"Replay frames end at {coverage['last_frame']['clock']}. Missing {', '.join(coverage['missing_segments'])}. "
              "The referee log still supplies final scores and events.", '']
    L += ['## Goals and build-up', table(R['goals'], [
        ('clock', lambda g: g['clock']), ('kind', lambda g: g['kind']), ('by', lambda g: g['by']),
        ('last toucher', lambda g: g['last_toucher']), ('scoring kick', lambda g: g['scoring_kick'] and
         f"{g['scoring_kick']['robot']} p{g['scoring_kick']['power']} from {g['scoring_kick']['from_']} {g['scoring_kick']['before_s']} s before"),
        ('last touches (s, side, robot)', lambda g: g['last_touches']), ('positions 10 s before', lambda g: g['at_minus10'])])]
    L += ['## Restarts', table(R['restarts'], [
        ('clock', lambda r: r['clock']), ('kind', lambda r: r['kind']), ('side', lambda r: r['who']), ('option', lambda r: r.get('option', '')),
        ('delay s', lambda r: r.get('delay', '')), ('taker', lambda r: r.get('taker', '')), ('power', lambda r: r.get('power', '')),
        ('aim', lambda r: r.get('aim', '')), ('target', lambda r: r.get('target', '')),
        ('next touch', lambda r: r.get('next_touch') and f"{r['next_touch']['who']} {r['next_touch']['robot']} +{r['next_touch']['after']} s"),
        ('lane blocked by', lambda r: r.get('lane_blocked_by') or ''),
        ('5 s', lambda r: r.get('out5', 'not taken')), ('10 s', lambda r: r.get('out10', '')), ('positions at kick', lambda r: r.get('at_kick', ''))])]
    L += ['## Passes', table(R['passes'], [
        ('clock', lambda p: p['clock']), ('side', lambda p: p['who']), ('from', lambda p: p['robot']), ('to', lambda p: p['target']),
        ('power', lambda p: p['power']), ('len m', lambda p: p['length']), ('receiver', lambda p: p['receiver']),
        ('t receive', lambda p: p['t_receive']), ('outcome', lambda p: p['outcome']), ('lane blocked', lambda p: p['lane_blocked_by'] or '')])]
    L += ['## Ownership conflicts (two of ours within 1 m of the ball)', table(R['conflicts'], [
        ('clock', lambda c: c['clock']), ('s', lambda c: c['duration']), ('robots', lambda c: '+'.join(c['robots'])),
        ('keeper', lambda c: c['keeper']), ('zone', lambda c: c['zone']), ('next touch', lambda c: c['next_touch'])])]
    L += ['## Clears in our third', table(R['clears'], [
        ('clock', lambda c: c['clock']), ('robot', lambda c: c['robot']), ('contact', lambda c: c['contact']),
        ('on ball s', lambda c: c['on_ball_s']), ('start to contact s', lambda c: c['session_to_contact_s']),
        ('total turn deg', lambda c: c['total_turn_deg']), ('power', lambda c: c['power']),
        ('outcome', lambda c: c['outcome'])])]
    L += ['## Their shots and our keeper', table(R['keeper_shots'], [
        ('clock', lambda k: k['clock']), ('shooter', lambda k: k['shooter']), ('keeper', lambda k: k['keeper']),
        ('power', lambda k: k['power']), ('speed', lambda k: k['speed']),
        ('on target', lambda k: k['on_target']), ('line y', lambda k: k['line_y']), ('gap at strike', lambda k: k['gap_start']),
        ('flight s', lambda k: k['flight_s']), ('keeper moved', lambda k: k['keeper_moved']), ('gap at arrival', lambda k: k['gap_arrival']),
        ('saved', lambda k: k['saved']), ('outcome', lambda k: k['outcome'])])]
    s = R['support']
    L += ['## Support depth when we attack', f"Ball more than {SUP_X} m into their half, live open play: off-ball field robot in our half "
          f"{s['deep']}/{s['frames']} frames ({s['deep_pct']}%); with our last touch {s['deep_our_ball']}/{s['frames_our_ball']} ({s['deep_pct_our_ball']}%). By quarter (all frames): " +
          ', '.join(f"Q{q} {v['deep']}/{v['frames']} ({v['deep_pct']}%)" for q, v in s['by_quarter'].items()), '']
    L += ['## Kick sessions']
    for w, S in R['kick_summary'].items():
        L.append(f"- {w}: {S['sessions']} sessions, {S['contact']} with contact, {S['whiffs']} without. By intent: {S['by_intent']}. By robot: {S['by_robot']}")
    L += ['', table(R['kicks'], [
        ('start', lambda k: k['start']['clock']), ('contact clock', lambda k: k['clock'] if k['contact'] else ''),
        ('side', lambda k: k['who']), ('robot', lambda k: k['robot']),
        ('power', lambda k: round(k['power'], 2)), ('aim°', lambda k: k['aim']),
        ('contact source', lambda k: k['contact_source'] or 'whiff'), ('intent', lambda k: k['intent']),
        ('outcome', lambda k: k['outcome'])])]
    L += ['', '## Flagged events', table(R['flags'], [
        ('clock', lambda f: f['clock']), ('q', lambda f: f['q']), ('what', lambda f: f['what']),
        ('png', lambda f: f"![]({png_dir}/{f['png']})" if f.get('png') else '')])]
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt replay events', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('replay'); ap.add_argument('--us', required=True, help='home, away, team name or externalTeamId')
    ap.add_argument('--out', required=True); ap.add_argument('--no-png', action='store_true')
    o = ap.parse_args(argv)
    R, F = analyse(os.path.abspath(o.replay), o.us)
    os.makedirs(o.out, exist_ok=True)
    png = f"{R['game']}_png"
    if not o.no_png: snapshots(R, F, os.path.join(o.out, png))
    open(os.path.join(o.out, R['game'] + '.json'), 'w').write(json.dumps(R, indent=1, default=str))
    open(os.path.join(o.out, R['game'] + '.md'), 'w').write(markdown(R, png))
    print(f"{R['game']}: {len(R['goals'])} goals, {len(R['kicks'])} kicks, {len(R['passes'])} passes, {len(R['restarts'])} restarts, "
          f"{len(R['conflicts'])} conflicts, {len(R['flags'])} flags -> {o.out}")


if __name__ == '__main__':
    main()
