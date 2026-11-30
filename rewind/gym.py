"""Scene injector: runs inside the official sim's game controller (mounted as extensions/game_control/gym.py).

Reads the scene file (/gym/scene.json, or $BTT_GYM_SCENE) = {"settle": s, "dur": s, "trials": [{"id", "ball": [x, y, z],
"robots": {"robot1": [x, y, yaw]}, "off": [names picked up], "setplay": name, "kicking": "home"|"away"|null}]}. For each
trial it holds play stopped, places the ball and robots, lets play run, and logs to <result_dir>/gym.jsonl. The referee
rules are off (no penalties, no restarts): a goal, the ball out for over 1 s, or "dur" seconds end the trial. Robots
and ball start at rest: the sim has no command that sets a velocity. After the last trial it writes <result_dir>/gym_done.
"""
import json
import math
import os
import time
from pathlib import Path

from core.physics_transport import PhysicsCommand

HL, GOAL_HALF, GOAL_H = 7.0, 1.3, 1.8
# seconds into the settle part: (when, what)
STEPS = ((0.0, "stop"), (0.8, "place"), (0.86, "release"), (-0.5, "place"), (-0.44, "release"))


class Gym:
    def __init__(self, service):
        self.s = service
        p = Path(os.environ.get("BTT_GYM_SCENE", "/gym/scene.json"))
        self.cfg = json.loads(p.read_text()) if p.exists() else None
        self.i, self.t0, self.done_steps, self.last_log, self.goal_at, self.run_started, self.out_at = 0, None, set(), -1.0, None, False, None
        self.out = Path(service.config.result_dir) / "gym.jsonl"
        self.touch = set()

    def send(self, cmd, **p):
        self.s.physics.client.send_command(PhysicsCommand(cmd), p)

    def game(self, **kw):
        self.s.controller.game.update(kw)
        self.s.controller.pending_publish = True

    def penalties(self, trial, world):
        off = set(trial.get("off", ()))
        for r in world.get("robots") or []:
            pl = self.s.controller.game["teams"][r["side"]]["players"][r["playerNumber"] - 1]
            pen = r["name"] in off
            pl["penalty"] = "pickedUp" if pen else "noPenalty"
            pl["secsTillUnpenalized"] = 999 if pen else 0

    def place(self, trial, world):
        for r in world.get("robots") or []:
            x, y, yaw = trial["robots"][r["name"]]
            q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            self.send("set_body_position", body_id=r["bodyId"], position=[x, y, 0.55], is_dragging=True)
            self.send("set_body_rotation", body_id=r["bodyId"], quat=q, is_dragging=True)
        self.send("set_body_position", body_id=world["ballBodyId"], position=trial["ball"], is_dragging=True)

    def release(self, trial, world):
        for r in world.get("robots") or []:
            yaw = trial["robots"][r["name"]][2]
            q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            self.send("set_body_rotation", body_id=r["bodyId"], quat=q, is_dragging=False)
            self.send("set_body_position", body_id=r["bodyId"], is_dragging=False, zero_velocity=True)
        self.send("set_body_position", body_id=world["ballBodyId"], is_dragging=False, zero_velocity=True)

    def write(self, rec):
        with self.out.open("a") as f:
            f.write(json.dumps(rec) + "\n")

    def step(self, world, t):
        """Called on every referee world frame while the match runs. True: the gym drives the game (skip the rules)."""
        if self.cfg is None:
            return False
        trials, settle, dur = self.cfg["trials"], self.cfg["settle"], self.cfg["dur"]
        if self.i >= len(trials):
            return True
        tr = trials[self.i]
        if self.t0 is None:
            self.t0, self.done_steps, self.last_log, self.goal_at, self.run_started, self.out_at = t, set(), -1.0, None, False, None
        u = t - self.t0
        for k, (when, what) in enumerate(STEPS):
            at = when if when >= 0 else settle + when
            if k in self.done_steps or u < at or self.run_started:
                continue
            self.done_steps.add(k)
            if what == "stop":
                self.write({"id": tr["id"], "off": tr.get("off", [])})
                self.penalties(tr, world)
                self.game(state="playing", setPlay="noSetPlay", kickingSide=None, stopped=True, secondaryTime=0)
                for r in world.get("robots") or []:
                    if r.get("upDot", 1.0) < 0.7:        # fallen in the last trial: restart its motion controller
                        self.send("reset_robot", robot_name=r["name"])
            elif what == "place":
                self.place(tr, world)
            else:
                self.release(tr, world)
        if u < settle:
            return True
        v = u - settle
        ball = world.get("ballPosition")
        if not self.run_started:
            self.run_started = True
            self.touch = set()
            sp = tr.get("setplay") or "noSetPlay"
            self.game(stopped=False, setPlay=sp, kickingSide=tr.get("kicking") if sp != "noSetPlay" else None,
                      secondaryTime=10 if sp != "noSetPlay" else 0)
        g = self.s.controller.game
        if g["setPlay"] != "noSetPlay" and (math.dist(ball[:2], tr["ball"][:2]) > 0.2 or v > 10.0):
            self.game(setPlay="noSetPlay", kickingSide=None, secondaryTime=0)
        self.touch |= {c["name"] for c in world.get("ballContacts") or []}
        if self.goal_at is None and abs(ball[0]) > HL + 0.11 and abs(ball[1]) < GOAL_HALF and ball[2] < GOAL_H:
            self.goal_at = v
            self.write({"id": tr["id"], "goal": "for" if ball[0] > 0 else "against", "v": round(v, 2)})
        if v - self.last_log >= 0.1 or v < self.last_log:
            self.last_log = v
            self.write({"id": tr["id"], "v": round(v, 2), "wall": round(time.time(), 3), "ball": [round(a, 3) for a in ball],
                        "rob": {r["name"]: [round(r["position"][0], 3), round(r["position"][1], 3), round(r["yaw"], 3),
                                            round(r.get("upDot", 1.0), 2)] for r in world.get("robots") or []},
                        "touch": sorted(self.touch), "sp": g["setPlay"]})
            self.touch = set()
        if self.out_at is None and (abs(ball[0]) > HL + 0.11 or abs(ball[1]) > 4.61):
            self.out_at = v                      # a match would stop here
        if v >= dur or (self.out_at is not None and v >= self.out_at + 1.0):
            self.write({"id": tr["id"], "end": round(v, 2)})
            self.i, self.t0 = self.i + 1, None
            if self.i >= len(trials):
                (self.out.parent / "gym_done").write_text("done\n")
        return True
