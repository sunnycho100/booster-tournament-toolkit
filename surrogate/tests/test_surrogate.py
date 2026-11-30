"""Surrogate checks: model tables, ball physics against the closed form, team views, seeded determinism, a short
match between the example and passive teams, param overrides, and calibration on the demo replay."""
import math
import os
import shutil
import tempfile
import unittest

from btt.replay import synth
from btt.surrogate import calibrate, params as P, run
from btt.surrogate.sim import Sim
from btt.surrogate.teams import PassiveTeam, make_team, team_view


class SurrogateTest(unittest.TestCase):
    def test_kick_table(self):
        self.assertEqual(P.kick_row(5.0)[1], 3.14)              # pass policy up to power 5
        self.assertEqual(P.kick_row(5.01)[1], 6.90)             # shoot policy strictly above 5, no blending across it
        self.assertAlmostEqual(P.kick_speed(2.5), (2.85 + 3.06) / 2)
        self.assertIsNone(P.curve_ab(math.radians(60), 1))     # outside the curve table
        a, b = P.curve_ab(0.0, 1)
        self.assertAlmostEqual(a, 0.172); self.assertAlmostEqual(b, 0.0089)
        a2, b2 = P.curve_ab(math.pi, 2)                         # team 2's frame is mirrored
        self.assertAlmostEqual(a2, a); self.assertAlmostEqual(b2, b)

    def test_free_roll(self):
        sim = Sim(PassiveTeam(), PassiveTeam(), seed=1)
        for r in sim.robots:
            r.x, r.y = 0.0, 4.4 if r.team == 1 else -4.4       # out of the ball's way
        sim.ball[:] = [-3.0, 0.0, P.R_BALL]
        v0 = 3.0
        sim.bv[:] = [v0, 0.0, 0.0]
        for _ in range(int(12 / P.DT)):
            sim.move_ball()
        A, B = P.ROLL_A, P.ROLL_B
        d = (v0 - A / B * math.log(1 + B * v0 / A)) / B         # rest distance of dv/dt = -(A + B v)
        self.assertAlmostEqual(sim.ball[0] + 3.0, d, delta=0.03 * d)

    def test_views_and_determinism(self):
        sim = Sim(PassiveTeam(), PassiveTeam(), seed=3)
        sim.ball[:] = [2.0, 1.0, P.R_BALL]
        self.assertEqual(team_view(sim, 2)[0], (-2.0, -1.0))
        r1 = run.play("example", "passive", matches=1, minutes=1.0, seed=5)[0]
        r2 = run.play("example", "passive", matches=1, minutes=1.0, seed=5)[0]
        r1.pop("wall_s"), r2.pop("wall_s")
        self.assertEqual(r1, r2)
        self.assertEqual(r1["errors"], [0, 0])
        self.assertGreater(r1["strikes"][0], 0)                 # the example team kicks; the passive one never does
        self.assertEqual(r1["strikes"][1], 0)

    def test_params_do_not_leak(self):
        Sim(PassiveTeam(), PassiveTeam(), params={"ROLL_A": 9.0})
        self.assertEqual(P.ROLL_A, 9.0)
        Sim(PassiveTeam(), PassiveTeam())
        self.assertEqual(P.ROLL_A, 0.39)
        with self.assertRaises(AssertionError):
            Sim(PassiveTeam(), PassiveTeam(), params={"NOT_A_PARAM": 1})
        self.assertIsInstance(make_team("btt.surrogate.teams:PassiveTeam"), PassiveTeam)

    def test_calibrate_demo(self):
        tmp = tempfile.mkdtemp()
        try:
            R = calibrate.fit([synth.make(os.path.join(tmp, "demo"))])
        finally:
            shutil.rmtree(tmp)
        self.assertGreater(R["walk"]["n"], 100)
        self.assertEqual(sorted(R["kick_speed"]), ["3", "4", "8"])
        self.assertGreater(R["kick_speed"]["8"]["median"], 5.0)   # the scripted shot leaves at about 6 m/s


if __name__ == "__main__":
    unittest.main()
