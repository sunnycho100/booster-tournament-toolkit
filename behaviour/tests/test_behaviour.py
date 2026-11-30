"""Behaviour checks: each review detector fires on a small hand-built game and stays quiet on its negative; the label
map; the open-loop grader; and labels, review, cases, check and audit end to end on the demo replay, with the example
adapter and with a minimal stand-in for a starter-framework agent."""
import json
import os
import shutil
import tempfile
import textwrap
import unittest

from btt.behaviour import audit, cases, check, review as A
from btt.behaviour.adapter import ExampleAdapter, load_adapter
from btt.behaviour.labelmap import LabelMap
from btt.behaviour.labels import label_rows
from btt.behaviour.views import views
from btt.replay import synth

OURS, THEIRS = ['robot1', 'robot2', 'robot3'], ['robot4', 'robot5', 'robot6']


def game(n, ball, pos, labels=None, vel=None, **kw):
    """n frames at 0.1 s. ball(j) -> xy, pos(j) -> {name: xy}, labels(j) -> {name: label}."""
    ts = [round(0.1 * j, 2) for j in range(n)]
    P = [dict(pos(j)) for j in range(n)]
    base = dict(ts=ts, clk=ts, B=[ball(j) for j in range(n)], V=[vel(j) if vel else (0.0, 0.0) for j in range(n)], P=P,
                YW=[{k: 0.0 for k in p} for p in P], UP=[{k: 1.0 for k in p} for p in P], live=[True] * n, sp=['noSetPlay'] * n,
                ks=[None] * n, L=[labels(j) if labels else None for j in range(n)], ours=OURS, theirs=THEIRS, a=1.0, us='home',
                touches=[], goals=[], shots=[], clears=[], restarts=[], passes=[], labelled=bool(labels), lm=LabelMap())
    base.update(kw)
    return A.G(**base)


def spread(j, **over):
    p = {'robot1': (-6.6, 0.0), 'robot2': (-2.0, 2.0), 'robot3': (-2.0, -2.0), 'robot4': (2.0, 1.0), 'robot5': (2.0, -1.0), 'robot6': (6.6, 0.0)}
    p.update(over)
    return p


# a starter-framework agent in miniature: the module layout and the calls FrameworkAdapter makes
FAKE = {
    'src/__init__.py': '',
    'src/framework/__init__.py': '',
    'src/framework/config.py': 'class SoccerConfig:\n    def __init__(self, team_id): self.team_id = team_id\n',
    'src/framework/types.py': '''
        from enum import Enum
        import math
        MAX_NUM_PLAYERS, KICKING_TEAM_NONE, ADULT_FIELD_DIMENSIONS = 20, 255, None
        GameState = Enum('GameState', 'INITIAL READY SET PLAYING FINISHED')
        SetPlay = Enum('SetPlay', 'NONE THROW_IN GOAL_KICK CORNER_KICK DIRECT_FREE_KICK INDIRECT_FREE_KICK PENALTY_KICK')
        Penalty = Enum('Penalty', 'NONE ILLEGAL_POSITIONING')
        class _Rec:
            def __init__(self, *a, **k): self.a, self.__dict__ = a, {**self.__dict__, **k}
        class TeamState(_Rec): pass
        class PlayerState(_Rec): pass
        class GameControlState(_Rec): pass
        class Context(_Rec): pass
        class BallState:
            def __init__(self, x, y): self.x, self.y = x, y
        class Pose2D:
            def __init__(self, x, y, theta): self.x, self.y, self.theta = x, y, theta
        class RobotState:
            def __init__(self, i, pose): self.player_id, self.pose = i, pose
        ''',
    'src/player.py': '''
        class Player:
            def __init__(self, i, cfg, backend): self.id, self._backend, self.action = i, backend, 'init'
        ''',
    'src/main.py': '''
        import math
        class SoccerSimAgent:
            def init_store(self, store): store.n = 0
            @staticmethod
            def play(ctx, players, store):
                store.n += 1
                b = ctx.ball
                near = min(ctx.teammates, key=lambda i: math.hypot(ctx.teammates[i].pose.x - b.x, ctx.teammates[i].pose.y - b.y))
                for p in players:
                    if ctx.game.state.name != 'PLAYING':
                        p.action = 'stopped'
                    elif p.id == near:
                        p.action = 'attack'
                        p._backend.kick(0.0, 5.0, b.x, b.y)
                    else:
                        p.action = 'support'
        ''',
}


class BehaviourTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.D = synth.make(os.path.join(cls.tmp, 'demo'))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def fires(self, pos, neg):
        self.assertTrue(pos, 'did not fire')
        self.assertFalse(neg, f'fired on the negative: {neg}')

    def test_detectors(self):
        g = game(25, lambda j: (-5.5, 1.0), lambda j: spread(j))
        h = game(25, lambda j: (-5.5, 1.0), lambda j: spread(j, robot2=(-5.3, 1.0)))
        self.fires(A.d_loose_ball_box(g), A.d_loose_ball_box(h))
        seq = ['keeper:home'] * 5 + ['keeper:clear_open'] * 5 + ['keeper:home'] * 5 + ['keeper:clear_open'] * 5
        g = game(20, lambda j: (-6, 0), lambda j: spread(j), labels=lambda j: {'robot1': seq[j]})
        h = game(20, lambda j: (-6, 0), lambda j: spread(j), labels=lambda j: {'robot1': 'keeper:home'})
        self.fires(A.d_keeper_flip(g), A.d_keeper_flip(h))
        aims = [0, 0, 90, 90, 0, 0, 90, 90]
        g = game(8, lambda j: (0, 0), lambda j: spread(j, robot2=(-0.3, 0)), labels=lambda j: {'robot2': f'attack:shoot (kick {aims[j]} deg, p5.00)'})
        h = game(8, lambda j: (0, 0), lambda j: spread(j, robot2=(-0.3, 0)), labels=lambda j: {'robot2': 'attack:shoot (kick 5 deg, p5.00)'})
        self.fires(A.d_aim_flip(g), A.d_aim_flip(h))
        sl = ['support:slot1', 'support:up', 'support:slot2', 'support:up', 'support:slot3']
        g = game(10, lambda j: (0, 0), lambda j: spread(j), labels=lambda j: {'robot3': sl[j // 2]})
        h = game(10, lambda j: (0, 0), lambda j: spread(j), labels=lambda j: {'robot3': 'support:slot1'})
        self.fires(A.d_support_flip(g), A.d_support_flip(h))
        c = dict(t=0.5, robot='robot2', on_ball_s=2.4, turn_deg=150, aim=10, outcome='opponent', session_to_contact_s=3.0)
        g = game(10, lambda j: (-5, 0), lambda j: spread(j), clears=[c])
        h = game(10, lambda j: (-5, 0), lambda j: spread(j), clears=[dict(c, on_ball_s=0.4, outcome='out, throw in won')])
        self.fires(A.d_slow_clear(g), A.d_slow_clear(h))
        r = dict(t=0.2, who='us', taken=True, kind='throw in', at_kick={'ball': (-4, 4.5)}, taker='robot2', power=1.0, aim=0, delay=8,
                 next_touch=dict(who='them', robot='robot4', after=2.0), out5='lost')
        g = game(10, lambda j: (-4, 4.5), lambda j: spread(j), restarts=[r])
        h = game(10, lambda j: (-4, 4.5), lambda j: spread(j), restarts=[dict(r, next_touch=dict(who='us', robot='robot3', after=2.0), out5='kept')])
        self.fires(A.d_restart_lost(g), A.d_restart_lost(h))
        ball = lambda j: (-3 + min(j, 10) * 0.1, 0)
        vel = lambda j: (1.0, 0) if j < 10 else (0, 0)
        p = dict(t=0.0, who='us', robot='robot2', target='robot3', power=1.0, target_position=(0.0, 0.0), received=False)
        g = game(40, ball, lambda j: spread(j, robot2=(-3.2, 0), robot3=(0.2, 0)), vel=vel, passes=[p], touches=[(0.0, 'us', 'robot2'), (2.0, 'them', 'robot4')])
        h = game(40, ball, lambda j: spread(j, robot2=(-3.2, 0), robot3=(0.2, 0)), vel=vel, passes=[dict(p, received=True)],
                 touches=[(0.0, 'us', 'robot2'), (2.0, 'us', 'robot3')])
        self.fires(A.d_pass_dies(g), A.d_pass_dies(h))
        d, T = A.roll_rest(1.5)
        rest = (-4 + d, 0)
        g = game(60, lambda j: (-4 + min(j * 0.1, T) * 1.0, 0), lambda j: spread(j, robot2=(rest[0], 0.5), robot4=(rest[0] + 3, 0)),
                 vel=lambda j: (1.5, 0), touches=[(0.0, 'them', 'robot5'), (T + 0.5, 'them', 'robot4')])
        h = game(60, lambda j: (-4 + min(j * 0.1, T) * 1.0, 0), lambda j: spread(j, robot2=(rest[0] - 6, 3), robot4=(rest[0] + 1, 0)),
                 vel=lambda j: (1.5, 0), touches=[(0.0, 'them', 'robot5'), (T + 0.5, 'them', 'robot4')])
        self.fires(A.d_receiver_late(g), A.d_receiver_late(h))
        s = dict(t=2.0, shooter='robot4', on_target=True, goal=False, line_y=0.2, speed=4)
        g = game(30, lambda j: (-4, 0), lambda j: spread(j, robot2=(-4.5, 0.2), robot4=(-3.7, 0)), shots=[s])
        h = game(30, lambda j: (-4, 0), lambda j: spread(j, robot2=(-6, 2), robot4=(-3.7, 0)), shots=[s])
        self.fires(A.d_no_poke(g), A.d_no_poke(h))
        g = game(60, lambda j: (0, 0), lambda j: spread(j, robot2=(0.2, 0), robot3=(-1, 2), robot4=(1, 2), robot5=(2, 2.5)), touches=[(0.0, 'us', 'robot2')])
        h = game(60, lambda j: (0, 0), lambda j: spread(j, robot2=(0.2, 0), robot3=(-1, -2), robot4=(1, 2), robot5=(2, 2.5)), touches=[(0.0, 'us', 'robot2')])
        self.fires(A.d_support_crowded(g), A.d_support_crowded(h))
        cov, off = A.mouth_cover((-3, 0), (-6.6, 0))
        self.assertTrue(off < 0.01 and 0.2 < cov < 0.4, (cov, off))
        g = game(10, lambda j: (-3, 0), lambda j: spread(j, robot1=(-6.6, 1.0)), shots=[s])
        h = game(10, lambda j: (-3, 0), lambda j: spread(j), shots=[s])
        self.fires(A.d_keeper_off_line(g), A.d_keeper_off_line(h))
        g = game(20, lambda j: (-5, 4.5), lambda j: spread(j, robot2=(-6, 1), robot3=(-5, 4.2)), sp=['throwIn'] * 20, ks=['us'] * 20)
        h = game(20, lambda j: (-5, 4.5), lambda j: spread(j, robot3=(-5, 4.2)), sp=['throwIn'] * 20, ks=['us'] * 20)
        self.fires(A.d_own_box_restart(g), A.d_own_box_restart(h))
        def ups():
            U = [{n: 1.0 for n in OURS + THEIRS} for _ in range(20)]
            for j in range(10, 20): U[j]['robot2'] = 0.1
            return U
        g = game(20, lambda j: (0, 0), lambda j: spread(j, robot2=(0, 0), robot3=(0.3, 0)), UP=ups())
        h = game(20, lambda j: (0, 0), lambda j: spread(j, robot2=(0, 0), robot3=(3, 0)), UP=ups())
        self.fires(A.d_falls(g), A.d_falls(h))
        g = game(120, lambda j: (-5.5, 1.0), lambda j: spread(j), goals=[dict(t=8.0, by='them', kick=None)],
                 shots=[dict(t=7.0, shooter='robot4', on_target=True, goal=True, line_y=0.1, speed=5)])
        F = A.run(g)
        ga = [f for f in F if f['cat'] == 'goal_against']
        self.assertIn('loose_ball_box', ' '.join(ga[0]['build_up']))
        self.assertTrue(any(f['cat'] == 'loose_ball_box' and f['led_to'] == 'goal' for f in F))

    def test_labelmap_and_grade(self):
        lm = LabelMap()
        self.assertEqual([lm.kind(x) for x in ('keeper:clear_open (27 deg, p4.00)', 'support:cover', 'attack:shoot (3 deg, p5.00)',
                                                'guard:home', 'penalized', 'kickoff')], ['clear', 'idle', 'play', 'idle', 'idle', 'play'])
        self.assertEqual((lm.role('guard:home'), lm.role('attack'), lm.role('stopped')), ('keeper', 'attack', None))
        self.assertEqual(lm.kick('attack:shoot (kick -12 deg, p8.00)'), (-12.0, 8.0))
        own = os.path.join(self.tmp, 'map.json')
        json.dump(dict(kinds=[['clear', ['boot']], ['idle', ['chill']], ['play', ['']]], roles={'keeper': ['gk']}), open(own, 'w'))
        self.assertEqual(LabelMap(own).kind('gk_boot'), 'clear')
        c = dict(id='x', kind='slow_clear', expected='CLEAR', event=dict(clock='0:10.0'), window=[5.0, 13.0])
        rows = [[5.0 + i * 0.1, {'1': 'support:cover', '3': 'keeper:clear_open (20 deg, p4.00)' if i >= 30 else 'keeper:home'}, '3'] for i in range(80)]
        r = check.grade(c, rows)
        self.assertEqual(r['lead_s'], 2.0)
        self.assertTrue(check.passed(r))
        rows = [[5.0 + i * 0.1, {'3': 'keeper:clear_open (170 deg, p4.00)'}, '3', (-5.5, 0.0), 0.0] for i in range(80)]
        self.assertTrue(check.grade(c, rows)['goalward'])
        self.assertFalse(check.passed(check.grade(c, rows)))
        self.assertTrue(check.to_mouth((-6.1, 0.08), -120))
        self.assertFalse(check.to_mouth((-5, 0), 30))

    def test_views_and_labels(self):
        V = views(self.D, 'away')
        self.assertEqual(V[0]['game']['state'], 'initial')                 # from match_started on
        after = next(v for v in V if v['t'] > 8.5)
        self.assertEqual(after['game']['score'], (0, 1))                     # the away side conceded
        self.assertAlmostEqual(V[0]['ours'][1][0], -1.5, places=3)           # robot4 at x 1.5, mirrored
        rows = label_rows(ExampleAdapter(), self.D, 'home', [(0.0, 2.0)])
        self.assertTrue(rows)
        self.assertEqual(rows[-1][1]['2'].split(' (')[0], 'attack:dribble')   # robot2 has the kickoff pass, 5.8 m out
        fw = os.path.join(self.tmp, 'fake_agent')
        for p, text in FAKE.items():
            os.makedirs(os.path.dirname(os.path.join(fw, p)), exist_ok=True)
            open(os.path.join(fw, p), 'w').write(textwrap.dedent(text))
        rows = label_rows(load_adapter('framework:' + fw), self.D, 'Home Demo', [(0.5, 1.0)])
        self.assertEqual({v.split(' (')[0] for r in rows for v in r[1].values()}, {'attack', 'support'})
        self.assertTrue(any('(kick 0 deg, p5.00)' in v for r in rows for v in r[1].values()))

    def test_review_cases_check_audit(self):
        out = os.path.join(self.tmp, 'rv')
        game, flags = A.review_one(self.D, 'away', out, adapter='example')
        self.assertEqual([f['cat'] for f in flags if f['cat'] == 'goal_against'], ['goal_against'])
        self.assertTrue(os.path.exists(os.path.join(out, 'demo.md')))
        spec = json.load(open(os.path.join(out, 'demo_clip.json')))
        self.assertEqual(spec[0]['us'], 'away')
        C = cases.cases_for(self.D, 'away')
        ga = [c for c in C if c['kind'] == 'goal_against']
        self.assertEqual(len(ga), 1)
        self.assertEqual(ga[0]['expected'], 'CLEAR')
        res = check.check(C, [('EX', 'example')])
        self.assertEqual(set(res), {c['id'] for c in C})
        L, _ = check.markdown(res, ['EX'], len(C))
        self.assertIn('| goal_against | CLEAR |', '\n'.join(L))
        R, g, found, tl = audit.audit(self.D, 'away', os.path.join(out, 'demo_labels.json'))
        self.assertIn('robot4', tl)
        self.assertIn('## flicker', audit.markdown(self.D, R, found, tl))


if __name__ == '__main__':
    unittest.main()
