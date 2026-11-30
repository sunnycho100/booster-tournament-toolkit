"""A small scripted replay in the Arena live format, for self-checks and offline demos (no real game data).

  btt replay synth OUT_DIR

26 s at 10 Hz between "Home Demo" (externalTeamId 1001) and "Away Demo" (1002), home attacking +x:
  4.6 s   home robot1 takes the kickoff with a wide pass (66 deg) toward robot2
  6.0 s   robot2 shoots (power 8) from (1.45, 1.8) and scores at 6.95 s: 1-0
  12.5 s  away robot4 takes its kickoff and puts the ball over the touchline
  17.0 s  home robot2 takes the throw-in, a pass that robot1 receives at 18.0 s
Event simTime = frame time + 1.0 s (the referee lag the tools fit)."""
import argparse
import gzip
import hashlib
import json
import math
import os

LAG = -1.0                     # frame time = event simTime + LAG
DT, END = 0.1, 26.0
TEAMS = {'home': ('Home Demo', '1001'), 'away': ('Away Demo', '1002')}
SIDE = {'robot1': 'home', 'robot2': 'home', 'robot3': 'home', 'robot4': 'away', 'robot5': 'away', 'robot6': 'away'}
NUM = {'robot1': 1, 'robot2': 2, 'robot3': 3, 'robot4': 1, 'robot5': 2, 'robot6': 3}
A_KO = math.atan2(2.2, 1.0)                                   # kickoff pass aim at robot2, world
A_SHOT = math.atan2(-2.1, 5.75)                               # shot aim from (1.45, 1.8)
A_OUT = math.atan2(4.8, -1.5)                                 # away kickoff, out over the touchline
A_TI = math.atan2(2.5 - 4.45, -0.5 + 1.4)                     # throw-in pass to robot1
BALL = [(0.0, (0.0, 0.0)), (4.6, (0.0, 0.0)), (5.6, (1.45, 1.8)), (6.0, (1.45, 1.8)), (6.95, (7.2, -0.3)),
        (9.0, (7.2, -0.3)), (9.01, (0.0, 0.0)), (12.5, (0.0, 0.0)), (14.2, (-1.5, 4.8)), (15.0, (-1.5, 4.8)),
        (15.01, (-1.4, 4.45)), (17.0, (-1.4, 4.45)), (18.0, (-0.6, 2.7)), (18.6, (0.6, 2.4)), (END, (0.6, 2.4))]
# robot keyframes: (t, x, y, yaw)
ROB = {
    'robot1': [(0, -1.3, 0.0, 0.0), (3.6, -1.3, 0.0, 0.0), (4.6, -0.3, 0.0, 0.0), (9.0, 1.0, 0.5, 0.0), (12.0, -0.8, 0.0, 0.0),
               (16.0, -0.5, 2.5, 1.57), (END, -0.5, 2.5, 1.57)],
    'robot2': [(0, 1.0, 2.2, A_SHOT), (5.0, 0.2, 1.95, A_SHOT), (6.0, 1.2, 1.95, A_SHOT), (6.2, 1.2, 1.95, A_SHOT), (9.0, 3.0, 1.0, 0.0),
               (12.0, -1.5, 1.5, 0.0), (16.0, -1.65, 3.6, A_TI), (17.0, -1.65, 4.6, A_TI), (17.2, -1.65, 4.6, A_TI), (END, -1.0, 3.5, A_TI)],
    'robot3': [(0, -6.5, 0.0, 0.0), (END, -6.5, 0.0, 0.0)],
    'robot4': [(0, 1.5, 0.0, math.pi), (9.0, 1.5, 0.0, math.pi), (11.5, 1.3, 0.0, math.pi), (12.5, 0.3, 0.0, math.pi), (13.0, 0.3, 0.0, math.pi),
               (END, 0.0, 1.0, math.pi)],
    'robot5': [(0, 3.0, -2.0, math.pi), (END, 3.0, -2.0, math.pi)],
    'robot6': [(0, 6.5, 0.0, math.pi), (6.5, 6.5, 0.4, math.pi), (END, 6.5, 0.0, math.pi)],
}
# kick command sessions: robot, start, end, world aim, power
KICKS = [('robot1', 4.0, 4.6, A_KO, 4.0), ('robot2', 5.7, 6.0, A_SHOT, 8.0), ('robot4', 12.0, 12.5, A_OUT, 4.0),
         ('robot2', 16.5, 17.0, A_TI, 3.0)]


def lerp(keys, t):
    if t <= keys[0][0]: return keys[0][1:]
    for a, b in zip(keys, keys[1:]):
        if a[0] <= t <= b[0]:
            u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 1.0
            return tuple(p + u * (q - p) for p, q in zip(a[1:], b[1:]))
    return keys[-1][1:]


def ball_xy(t):
    for a, b in zip(BALL, BALL[1:]):
        if a[0] <= t <= b[0]:
            u = (t - a[0]) / (b[0] - a[0])
            return tuple(p + u * (q - p) for p, q in zip(a[1], b[1]))
    return BALL[-1][1]


def frame(t):
    robots = []
    for nm in SIDE:
        x, y, th = lerp(ROB[nm], t)
        robots.append(dict(name=nm, side=SIDE[nm], teamNumber=1 if SIDE[nm] == 'home' else 2, playerNumber=NUM[nm],
                           basePosition=[x, y, 0.55], baseQuaternion=[math.cos(th / 2), 0.0, 0.0, math.sin(th / 2)], upDot=1.0))
    cmds = []
    for i, (nm, t0, t1, aim, power) in enumerate(KICKS):
        if t0 <= t <= t1 + 1e-9:
            th = lerp(ROB[nm], t)[2]
            cmds.append(dict(robot_name=nm, kick=dict(active=True, session_id=i + 1, power=power,
                                                      direction=math.atan2(math.sin(aim - th), math.cos(aim - th)))))
    bx, by = ball_xy(t)
    return dict(time=round(t, 3), ball=dict(position=[bx, by, 0.11]), robots=robots,
                commandIntents=dict(robots=cmds, game=dict(sides='homeDefendsLeftGoal')))


def events():
    E = []
    score = {'home': 0, 'away': 0}
    def ev(t, typ, game, actor=None, outcome=None, running_from=None):
        s = t - LAG                                   # event simTime
        rem = 600.0 if running_from is None else 600.0 - (s - running_from)
        E.append(dict(eventId=f'demo:{len(E) + 1}', sequence=len(E) + 1, wallTime=1.0e9 + s, simTime=round(s, 3), type=typ,
                      timing=dict(timeRemaining=round(rem, 3)), actor=actor, outcome=outcome or {},
                      game=dict(dict(phase='firstHalf', droppedBall=False, stopped=False, secondaryTime=0), **game), score=dict(score)))
    K0 = 4.0 - LAG                                    # first kickoff (sim time): the clock runs from here
    g = lambda st, sp='noSetPlay', ks=None, stopped=False: dict(state=st, setPlay=sp, kickingSide=ks, stopped=stopped)
    ev(-1.0, 'match_started', g('initial'))
    ev(0.0, 'state_changed', g('ready', 'kickOff', 'home'))
    ev(2.0, 'state_changed', g('set', 'kickOff', 'home'))
    ev(4.0, 'state_changed', g('playing', 'kickOff', 'home'), running_from=K0)
    ev(4.6, 'ball_touch', g('playing', 'kickOff', 'home'), dict(side='home', robotName='robot1', playerNumber=1), running_from=K0)
    ev(4.6, 'ball_free', g('playing'), running_from=K0)
    ev(6.0, 'ball_touch', g('playing'), dict(side='home', robotName='robot2', playerNumber=2), running_from=K0)
    score['home'] = 1
    ev(6.95, 'goal', g('ready', 'kickOff', 'away'), dict(side='home', teamName=TEAMS['home'][0], externalTeamId=TEAMS['home'][1]),
       dict(reason='ball_crossed_goal_line'), running_from=K0)
    ev(9.0, 'state_changed', g('set', 'kickOff', 'away'), running_from=K0)
    ev(12.0, 'state_changed', g('playing', 'kickOff', 'away'), running_from=K0)
    ev(12.5, 'ball_touch', g('playing', 'kickOff', 'away'), dict(side='away', robotName='robot4', playerNumber=1), running_from=K0)
    ev(12.5, 'ball_free', g('playing'), running_from=K0)
    ev(14.4, 'throw_in_setup', g('playing', 'throwIn', 'home', True), dict(side='home', teamName=TEAMS['home'][0]), running_from=K0)
    ev(16.0, 'throw_in_start', g('playing', 'throwIn', 'home'), dict(side='home', teamName=TEAMS['home'][0]), running_from=K0)
    ev(17.0, 'ball_touch', g('playing', 'throwIn', 'home'), dict(side='home', robotName='robot2', playerNumber=2), running_from=K0)
    ev(17.0, 'ball_free', g('playing'), running_from=K0)
    ev(END - 0.5, 'match_finished', g('finished'), running_from=K0)
    return E


def make(out):
    os.makedirs(out, exist_ok=True)
    F = [frame(i * DT) for i in range(int(END / DT) + 1)]
    segs = []
    for k in range(0, len(F), 100):
        part = F[k:k + 100]
        path = f'seg_{k // 100:06d}.jsonl.gz'
        data = gzip.compress(''.join(json.dumps(f) + '\n' for f in part).encode(), mtime=0)
        open(os.path.join(out, path), 'wb').write(data)
        segs.append(dict(index=k // 100, path=path, frameCount=len(part), startTime=part[0]['time'], endTime=part[-1]['time'],
                         bytes=len(data), sha256=hashlib.sha256(data).hexdigest()))
    teams = {s: dict(teamName=n, externalTeamId=i, side=s, score=1 if s == 'home' else 0) for s, (n, i) in TEAMS.items()}
    m = dict(matchId='demo', state='finished', format='live', segments=segs, events=events(),
             match=dict(matchId='demo', status='finished', teams=teams, score={'home': 1, 'away': 0}, startedAtWallTime=1.0e9))
    json.dump(m, open(os.path.join(out, 'manifest.json'), 'w'))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt replay synth', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    print(make(ap.parse_args(argv).out))


if __name__ == '__main__':
    main()
