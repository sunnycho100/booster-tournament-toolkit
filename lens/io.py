"""Read Arena live-format replays: a folder with manifest.json and seg_*.jsonl.gz frame segments.

Frames are dicts with time, ball.position [x, y, z], robots (name, side, playerNumber, basePosition, baseQuaternion
[w, x, y, z], upDot) and commandIntents (each robot's active kick command: direction relative to the body, power).
The manifest holds the match (teams, score) and the referee's event log. Event simTime runs ahead of frame time by a
per-match lag (about 1.4 s), so lagfit() finds it from where the touching robots stand."""
import bisect
import glob
import gzip
import json
import math
import os
import statistics


def load(D):
    """(manifest, frames sorted by time) of replay folder D."""
    m = json.load(open(os.path.join(D, 'manifest.json')))
    F = []
    for p in sorted(glob.glob(os.path.join(D, 'seg_*.jsonl.gz'))):
        for line in gzip.open(p, 'rt'):
            try:
                F.append(json.loads(line))
            except ValueError:
                pass                       # some server segments split a line across files
    F = [f for f in F if isinstance(f, dict) and 'time' in f]
    F.sort(key=lambda d: d['time'])
    return m, F


def yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def sessions(F):
    """Kick command sessions (robot, session_id): start and end time, side, last power, world aim, ball position."""
    side = {r['name']: r['side'] for r in F[len(F) // 2]['robots']}
    out, last = [], {}
    for d in F:
        pos = {r['name']: r for r in d['robots']}
        for rc in (d.get('commandIntents') or {}).get('robots', []):
            k = rc.get('kick') or {}
            nm = rc['robot_name']
            r = pos.get(nm)
            if not k.get('active') or r is None:
                continue
            sid = (nm, k.get('session_id'))
            fd = wrap(yaw(r['baseQuaternion']) + k['direction'])
            e = dict(t=d['time'], t_end=d['time'], robot=nm, side=side.get(nm), power=round(k['power']),
                     fdir=fd, bx=d['ball']['position'][0], by=d['ball']['position'][1])
            if sid in last:
                last[sid].update(t_end=d['time'], power=e['power'], fdir=e['fdir'], bx=e['bx'], by=e['by'])
            else:
                out.append(e)
                last[sid] = e
    return out


def ball_at(F, t):
    """The first frame at or after time t."""
    i = bisect.bisect_left(F, t, key=lambda f: f['time'])
    return F[min(i, len(F) - 1)]


def lagfit(F, touches):
    """Frame time = event simTime + OFF; OFF (-2.5 to 0 s) puts the referee's touching robots nearest the ball."""
    ts = [f['time'] for f in F]

    def err(off):
        d = []
        for e in (touches[::3] if len(touches) > 30 else touches):
            f = F[min(bisect.bisect_left(ts, e['simTime'] + off), len(F) - 1)]
            r = [r for r in f['robots'] if r['name'] == e['actor'].get('robotName') and r['side'] == e['actor']['side']]
            if r:
                d.append(math.hypot(r[0]['basePosition'][0] - f['ball']['position'][0],
                                    r[0]['basePosition'][1] - f['ball']['position'][1]))
        return statistics.median(d) if d else 9
    return min((o / 10 for o in range(-25, 1)), key=err)


def touches(m):
    return [e for e in sorted(m['events'], key=lambda e: e['simTime'])
            if e['type'] == 'ball_touch' and (e.get('actor') or {}).get('side')]


def clock_fn(m, lag):
    """Game clock (s since kickoff, 0 to 600) at frame time t, from the referee's timing snapshots."""
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    rt = [e['simTime'] for e in ev]

    def clk(t):
        t -= lag
        i = max(bisect.bisect_right(rt, t) - 1, 0)
        g = ev[i].get('game') or {}
        rem = (ev[i].get('timing') or {}).get('timeRemaining', 600.0)
        if not g.get('stopped') and (g.get('state') == 'playing' or g.get('state') in ('ready', 'set') and rem < 600):
            rem -= t - rt[i]
        return 600 - rem
    return clk


def side_of(m, team):
    """'home' or 'away' for a team given as a side, a team name or an externalTeamId."""
    if team in ('home', 'away'):
        return team
    teams = m['match']['teams']
    s = next((s for s, v in teams.items() if team in (v.get('teamName'), str(v.get('externalTeamId')))), None)
    if s is None:
        raise ValueError(f'team {team!r} is not in this replay (teams: {[v.get("teamName") for v in teams.values()]})')
    return s


def attack_sign(F, side):
    """+1 if side attacks +x in world coordinates. Home attacks +x unless commandIntents says the home team defends right."""
    sides = next((((f.get('commandIntents') or {}).get('game') or {}).get('sides') for f in F
                  if ((f.get('commandIntents') or {}).get('game') or {}).get('sides')), 'homeDefendsLeftGoal')
    return (1.0 if side == 'home' else -1.0) * (1.0 if sides == 'homeDefendsLeftGoal' else -1.0)
