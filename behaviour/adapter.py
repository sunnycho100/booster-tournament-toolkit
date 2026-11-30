"""Agent adapters for open-loop behaviour tests: play one real frame, return each robot's decision.

An adapter is any object with
  reset()          before a replay (fresh in-match memory)
  step(view)       one frame of btt.behaviour.views.views(); returns {player number: (label, kick)} for its three robots,
                   label a short decision name ("attack", "support:cover", "keeper:clear") and kick None or
                   (direction, power) of the kick it commands (direction relative to the body, rad)

load_adapter(spec):
  example             ExampleAdapter below: nearest robot attacks, the robot nearest our goal keeps, the rest support
  framework:DIR       an agent built on Booster's starter framework (DIR/src/main.py SoccerSimAgent.play), run unchanged;
                      the label is its Player.action
  MODULE:CLASS        your own adapter class, constructed with no arguments
The label map (labelmap.py) turns your label names into the kinds the checks use."""
import importlib
import importlib.util
import math
import sys
import types
from pathlib import Path

SP = dict(noSetPlay="NONE", kickOff="NONE", throwIn="THROW_IN", goalKick="GOAL_KICK", cornerKick="CORNER_KICK",
          directFreeKick="DIRECT_FREE_KICK", indirectFreeKick="INDIRECT_FREE_KICK", penaltyKick="PENALTY_KICK")


class ExampleAdapter:
    """A rule-of-thumb team, enough to exercise every check. Labels: keeper:home, keeper:clear, attack:shoot,
    attack:dribble, support:cover, stopped."""

    def reset(self):
        pass

    def step(self, v):
        bx, by = v["ball"]
        ours = v["ours"]
        if v["game"].get("state") != "playing" or v["game"].get("stopped"):
            return {pn: ("stopped", None) for pn in ours}
        keeper = min(ours, key=lambda p: math.hypot(ours[p][0] + 7.0, ours[p][1]))
        field = [p for p in ours if p != keeper]
        att = min(field, key=lambda p: math.dist(ours[p][:2], (bx, by))) if field else None
        out = {}
        for pn, (x, y, th) in ours.items():
            if pn == keeper:
                if bx < -5.0 and math.dist((x, y), (bx, by)) < 1.5:
                    out[pn] = ("keeper:clear", (math.atan2(math.copysign(3.0, by or 1.0) - by, -bx) - th, 6.0))
                else:
                    out[pn] = ("keeper:home", None)
            elif pn == att:
                d = math.hypot(7.0 - bx, by)
                out[pn] = ("attack:shoot" if d < 5 else "attack:dribble", (math.atan2(-by, 7.0 - bx) - th, 8.0 if d < 5 else 4.0))
            else:
                out[pn] = ("support:cover", None)
        return out


class _Backend:
    mode, fall_down_state = "walk", "normal"

    def __init__(self): self.vel, self.kick_cmd = (0.0, 0.0, 0.0), None
    def set_velocity(self, vx, vy, vyaw): self.vel, self.kick_cmd = (vx, vy, vyaw), None
    def kick(self, direction, power, bx, by): self.vel, self.kick_cmd = (0.0, 0.0, 0.0), (direction, power)
    def release_kick(self): self.kick_cmd = None
    def request_mode(self, mode): pass
    def get_up(self): pass


_n = [0]


class FrameworkAdapter:
    """A starter-framework agent from DIR/src. Its play() gets a Context built from the replay frame; the commands it
    sends are recorded, never executed. no_opponents=True leaves the opponents out (an own-team ground-truth scene)."""

    def __init__(self, agent_dir, no_opponents=False):
        from btt.surrogate.teams import install_stubs
        install_stubs()
        src = Path(agent_dir).resolve() / "src"
        _n[0] += 1
        name = f"btt_agent_{_n[0]}"
        pkg = types.ModuleType(name)
        pkg.__path__ = [str(src)]
        sys.modules[name] = pkg
        spec = importlib.util.spec_from_file_location(f"{name}.main", src / "main.py")
        self.M = importlib.util.module_from_spec(spec)
        sys.modules[f"{name}.main"] = self.M
        spec.loader.exec_module(self.M)
        self.T, self.P, self.C = (importlib.import_module(f"{name}.{x}") for x in ("framework.types", "player", "framework.config"))
        self.no_opp = no_opponents
        self.reset()

    def reset(self):
        self.ps = [self.P.Player(i + 1, self.C.SoccerConfig(team_id=1), _Backend()) for i in range(3)]
        self.store = types.SimpleNamespace()
        self.M.SoccerSimAgent.init_store(None, self.store)

    def step(self, v):
        T, g = self.T, v["game"]
        ks = g.get("kickingSide")
        team = lambda num, pset, score: T.TeamState(team_number=num, score=score, players=tuple(
            T.PlayerState(penalty=T.Penalty.ILLEGAL_POSITIONING if i + 1 in pset else T.Penalty.NONE) for i in range(T.MAX_NUM_PLAYERS)))
        me = v.get("side")
        gs = T.GameControlState(state=T.GameState[g["state"].upper()], set_play=T.SetPlay[SP.get(g.get("setPlay"), "NONE")],
                                kicking_team=(T.KICKING_TEAM_NONE if not ks else (1 if ks == me else 2)),
                                secondary_time=int(g.get("secondaryTime") or 0), stopped=bool(g.get("stopped")),
                                teams=(team(1, v["pen_us"], g["score"][0]), team(2, v["pen_them"], g["score"][1])))
        ctx = T.Context(now=v["t"], dt=0.1, team_id=1, field=T.ADULT_FIELD_DIMENSIONS, game=gs, ball=T.BallState(*v["ball"]),
                        teammates={i: T.RobotState(i, T.Pose2D(*p)) for i, p in v["ours"].items()},
                        opponents={} if self.no_opp else {i: T.RobotState(i, T.Pose2D(*p)) for i, p in v["theirs"].items()})
        for p in self.ps:
            p.context = ctx
            p._backend.fall_down_state = "fallen" if p.id in v["down"] else "normal"
        self.M.SoccerSimAgent.play(ctx, self.ps, self.store)
        return {p.id: (str(getattr(p, "action", "")), p._backend.kick_cmd) for p in self.ps}


def load_adapter(spec):
    if spec == "example":
        return ExampleAdapter()
    if spec.startswith("framework:"):
        return FrameworkAdapter(spec[len("framework:"):])
    if ":" in spec:
        mod, cls = spec.rsplit(":", 1)
        return getattr(importlib.import_module(mod), cls)()
    raise ValueError(f"unknown adapter {spec!r}: example, framework:DIR or MODULE:CLASS")
