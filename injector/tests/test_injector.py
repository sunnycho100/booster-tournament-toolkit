"""Injector checks without the official sim: the patch, the in-sim injector against a stub game controller, scene
building from the demo replay, grading and the run queue."""
import json
import math
import os
import shutil
import sys
import tempfile
import types
import unittest

from btt.injector import grade, patch, queue, scenes, table
from btt.replay import synth

SERVICE = ("class Service:\n    def on_world(self, world, frame_time, dt):\n        if True:\n"
           "            self.rules.update(self.controller, world, dt)\n            self.publish()\n")


class FakeService:
    """The parts of the sim's game-control service the injector touches."""
    def __init__(self, result_dir):
        self.sent = []
        self.config = types.SimpleNamespace(result_dir=result_dir)
        self.physics = types.SimpleNamespace(client=types.SimpleNamespace(send_command=lambda c, p: self.sent.append((c, p))))
        players = lambda: [dict(penalty="noPenalty", secsTillUnpenalized=0) for _ in range(3)]
        self.controller = types.SimpleNamespace(game=dict(setPlay="noSetPlay", teams={"home": dict(players=players()),
                                                                                    "away": dict(players=players())}),
                                                pending_publish=False)


class InjectorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.D = synth.make(os.path.join(cls.tmp, 'demo'))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def test_patch(self):
        out = patch.patch(SERVICE)
        self.assertIn("Gym(self)", out)
        self.assertLess(out.index("_gym.step"), out.index("self.rules.update"))
        with self.assertRaises(ValueError):
            patch.patch(out)                                  # patched twice
        with self.assertRaises(ValueError):
            patch.patch("class Service: pass\n")              # another sim version

    def test_gym_in_stub_sim(self):
        core = types.ModuleType("core"); pt = types.ModuleType("core.physics_transport")
        pt.PhysicsCommand = lambda name: name
        sys.modules.update({"core": core, "core.physics_transport": pt})
        scene = os.path.join(self.tmp, "scene.json")
        json.dump(dict(settle=1.0, dur=3.0, trials=[dict(id="s|real|0", ball=[-5.0, 0.0, 0.11], robots={f"robot{i}": [0.0, i, 0.0] for i in range(1, 7)},
                                                          off=["robot5"], setplay="noSetPlay", kicking=None)]), open(scene, "w"))
        os.environ["BTT_GYM_SCENE"] = scene
        try:
            from btt.injector.gym import Gym
            svc = FakeService(self.tmp)
            g = Gym(svc)
            for i in range(200):                               # 30 Hz world frames; the ball rolls into our goal
                t = i / 30
                bx = -5.0 - max(0.0, t - 1.5) * 2.0
                world = dict(robots=[dict(name=f"robot{k}", side="home" if k <= 3 else "away", playerNumber=(k - 1) % 3 + 1, bodyId=k,
                                          position=[0.0, k, 0.5], yaw=0.0, upDot=1.0) for k in range(1, 7)],
                             ballBodyId=99, ballPosition=[bx, 0.0, 0.11], ballContacts=[])
                self.assertTrue(g.step(world, t))
        finally:
            del os.environ["BTT_GYM_SCENE"]
        recs = [json.loads(line) for line in open(os.path.join(self.tmp, "gym.jsonl"))]
        self.assertEqual(recs[0], {"id": "s|real|0", "off": ["robot5"]})
        goal = [r for r in recs if "goal" in r]
        self.assertEqual(goal[0]["goal"], "against")
        self.assertAlmostEqual(goal[0]["v"], 1.57, places=1)  # ball past x -7.11 at 2.57 s, 1.0 s of settle before the run
        self.assertTrue(os.path.exists(os.path.join(self.tmp, "gym_done")))
        self.assertEqual(svc.controller.game["teams"]["away"]["players"][1]["penalty"], "pickedUp")
        placed = [p for c, p in svc.sent if c == "set_body_position" and p.get("body_id") == 99 and "position" in p]
        self.assertEqual(placed[0]["position"], [-5.0, 0.0, 0.11])
        G = grade.trials_of(recs)["s|real|0"]
        self.assertEqual(grade.grade(G)["goal"], "against")

    def test_grade(self):
        f = lambda v, bx, touch: dict(id="a", v=v, ball=[bx, 0.0, 0.11], rob={"robot1": [bx, 0.1, 0, 1.0], "robot4": [3, 0, 0, 0.2]}, touch=touch)
        g = grade.grade(grade.trials_of([f(0.0, -5.0, []), f(0.1, -6.0, ["robot1"]), {"id": "a", "goal": "against", "v": 0.2}, {"id": "a", "end": 1.2}])["a"])
        self.assertEqual((g["goal"], g["first"], g["our_touch_v"], g["min_goal_dist"], g["fell"], g["done"]), ("against", "robot1", 0.1, 1.0, ["robot4"], True))
        wide = grade.trials_of([dict(f(0.0, -5.0, []), ball=[-7.3, 3.0, 0.1]), f(0.1, -7.2, []), {"id": "a", "goal": "against", "v": 0.1}])
        self.assertIsNone(grade.grade(wide["a"])["goal"])           # out wide first: nothing after it counts
        S, dropped = table.summarise([dict(id="k|real|0", **g), dict(id="k|real|1", **dict(g, goal=None, done=False))])
        self.assertEqual((S[0]["n"], S[0]["goal_against"], dropped), (1, 100.0, 1))

    def test_scenes_from_replay(self):
        S = scenes.from_replay(self.D, "Away Demo", goals_against=True)
        self.assertEqual(len(S), 1)
        s = S[0]
        self.assertEqual(s["kind"], "goal_against")
        self.assertEqual(s["ball_speed"], 0.0)
        self.assertAlmostEqual(s["lead"], 4.1, places=1)              # the ball is still until the kickoff at 4.6 s
        x, y, th = s["robots"]["robot1"]                              # away robot4 at (1.5, 0) facing -x, mirrored
        self.assertEqual((x, y), (-1.5, 0.0))
        self.assertAlmostEqual(math.cos(th), 1.0, places=3)
        self.assertEqual(len(scenes.variants("grid")), 15)
        C = scenes.chunks(S, "real,goalside:1", reps=3, per_chunk=4)
        self.assertEqual([len(c["trials"]) for c in C], [4, 2])
        at = scenes.from_replay(self.D, "home", at=[13.0])
        self.assertEqual(at[0]["setplay"], "throwIn")
        self.assertEqual(at[0]["kicking"], "home")

    def test_queue(self):
        d = os.path.join(self.tmp, "q")
        os.makedirs(d)
        for i in range(3):
            json.dump({}, open(os.path.join(d, f"chunk_{i:02d}.json"), "w"))
        queue.main([d, "--cmd", f"{sys.executable} -c pass", "--parallel", "2"])
        self.assertEqual(sorted(os.listdir(d)), ["done_00.json", "done_01.json", "done_02.json", "run.log"])


if __name__ == "__main__":
    unittest.main()
