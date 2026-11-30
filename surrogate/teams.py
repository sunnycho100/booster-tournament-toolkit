"""Team adapters for the surrogate. A team is any object with:

  bind(sim, team, backends)   once; team is 1 or 2, backends[i] drives robot i + 1 of that team
  act(sim)                    every tick (1/30 s); read the world with team_view(sim, team) and game_dict()
  errors                      number of exceptions it raised (reported in the result)

A backend has set_velocity(vx, vy, vyaw) (body frame, m/s and rad/s; ignored while a kick runs), kick(direction,
power, ball_x, ball_y) (direction relative to the body, rad; power 1 to 10; it starts or steers the kick skill),
release_kick(), request_mode("walk"), get_up(), and the mode and fall_down_state properties, like the real robot
backend. Team views are in the team's own frame: it attacks +x.

make_team(spec) builds one from a spec string:
  example                  the small example team in example_agent.py
  passive                  never moves
  official                 Booster's official AI, run from your Booster Studio install ($BTT_OFFICIAL_AGENT is the
                           com.booster.default3v3ai.agent file; needs py_trees)
  framework:DIR[:K=V,...]  an agent built on Booster's starter framework (DIR/src/main.py SoccerSimAgent.play), run
                           unchanged; K=V overrides land on its param module (a tuple value is written A|B)
  MODULE:CLASS             your own team class (importable module path), constructed with no arguments
"""

from __future__ import annotations

import importlib
import importlib.util
import inspect
import itertools
import logging
import os
import sys
import types
import zipfile
from pathlib import Path

CACHE = Path(os.environ.get("BTT_CACHE", Path.home() / ".cache" / "btt"))
OFFICIAL_AGENT = Path(os.environ.get("BTT_OFFICIAL_AGENT", "/Applications/Booster Studio.app/Contents/Resources/app/booster-native/"
                                     "statics/ai-agent/football3v3/com.booster.default3v3ai.agent"))
DT = 1 / 30
_counter = itertools.count()


class _Stub(types.ModuleType):
    """Module whose every attribute is a do-nothing class (ROS and SDK imports that strategy code never calls here)."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        cls = type(name, (), {"__init__": lambda self, *a, **k: None})
        setattr(self, name, cls)
        return cls


def install_stubs():
    for n in ("booster_agent_framework", "rclpy", "rclpy.node", "rclpy.qos", "rclpy.executors", "rclpy.context",
              "std_msgs", "std_msgs.msg", "geometry_msgs", "geometry_msgs.msg", "rcl_interfaces", "rcl_interfaces.msg",
              "boosteros", "boosteros.robots", "boosteros.robots.booster"):
        sys.modules.setdefault(n, _Stub(n))


def team_view(sim, team):
    """Ball and robots in this team's frame: ((bx, by), {pid: (x, y, th)} own, {pid: (x, y, th)} opponents)."""
    bx, by = sim.view(team, sim.ball[0], sim.ball[1])
    own, opp = {}, {}
    for r in sim.robots:
        x, y = sim.view(team, r.x, r.y)
        (own if r.team == team else opp)[r.pid] = (x, y, sim.view_th(team, r.th))
    return (bx, by), own, opp


class PassiveTeam:
    errors = 0

    def bind(self, sim, team, backends):
        pass

    def act(self, sim):
        pass


class FrameworkTeam:
    """An agent on Booster's starter framework, loaded from DIR/src and run unchanged."""

    def __init__(self, agent_dir, overrides=None):
        install_stubs()
        logging.getLogger().setLevel(logging.ERROR)            # framework agents log every frame at INFO
        self.dir = Path(agent_dir).resolve()
        self.errors = 0
        name = f"agent_{next(_counter)}"
        src = self.dir / "src"
        spec = importlib.util.spec_from_file_location(name, src / "__init__.py", submodule_search_locations=[str(src)])
        pkg = importlib.util.module_from_spec(spec)
        sys.modules[name] = pkg
        spec.loader.exec_module(pkg)
        self.main = importlib.import_module(f"{name}.main")
        self.T = importlib.import_module(f"{name}.framework.types")
        self.codec = importlib.import_module(f"{name}.framework.game_codec").game_control_state_from_dict
        self.Config = importlib.import_module(f"{name}.framework.config").SoccerConfig
        self.Player = importlib.import_module(f"{name}.player").Player
        # get-up (S2 real matches): the template's ensure_ready re-issues get_up and walk mode mid-recovery, so the robot
        # never gets up and is removed after 10 s; agents that skip get_up while "getting_up" recover in 3 to 6 s
        fixed = '"getting_up"' in inspect.getsource(self.Player.ensure_ready)
        self.getup_fail_p, self.getup_range = (0.0, (3.0, 6.0)) if fixed else (1.0, (3.0, 6.0))
        par = sys.modules.get(f"{name}.param")
        for k, v in (overrides or {}).items():         # param.X readers and every `from .param import *` copy see these
            assert par is not None and hasattr(par, k), k
            if isinstance(v, str):                      # typed by the default: tuples as A|B, strings as is, else a number
                d = getattr(par, k)
                v = tuple(x for x in v.split("|") if x) if isinstance(d, tuple) else v if isinstance(d, str) else float(v)
            for mn, mod in list(sys.modules.items()):
                if (mn == name or mn.startswith(name + ".")) and mod is not None and hasattr(mod, k):
                    setattr(mod, k, v)

    def bind(self, sim, team, backends):
        self.team = team
        cfg = self.Config(team_id=team)
        self.players = [self.Player(i + 1, cfg, b) for i, b in enumerate(backends)]
        self.store = types.SimpleNamespace()
        self.main.SoccerSimAgent.init_store(None, self.store)   # init_store never reads self
        self.field = self.T.ADULT_FIELD_DIMENSIONS

    def act(self, sim):
        T = self.T
        now = sim.t
        (bx, by), own, opp = team_view(sim, self.team)
        ctx = T.Context(now=now, dt=DT, team_id=self.team, field=self.field, game=self.codec(sim.game_dict()),
                        ball=T.BallState(x=bx, y=by, last_seen_at=now),
                        teammates={i: T.RobotState(i, T.Pose2D(*p), now) for i, p in own.items()},
                        opponents={i: T.RobotState(i, T.Pose2D(*p), now) for i, p in opp.items()})
        for p in self.players:
            p.context = ctx
        try:
            self.main.SoccerSimAgent.play(ctx, self.players, self.store)
        except Exception:                                       # the real runtime logs and stops every player
            self.errors += 1
            if self.errors == 1:
                logging.getLogger("surrogate").exception("play() failed in %s", self.dir.name)
            for p in self.players:
                try:
                    p.stop()
                except Exception:
                    pass


def _official_site():
    if not OFFICIAL_AGENT.exists():
        raise FileNotFoundError(f"official AI agent not found at {OFFICIAL_AGENT}; set BTT_OFFICIAL_AGENT to your Booster Studio copy")
    site = CACHE / "official_ai" / "agent" / "com_booster_default3v3ai" / "lib" / "python3.10" / "site-packages"
    if not site.exists():
        zipfile.ZipFile(OFFICIAL_AGENT).extractall(CACHE / "official_ai")
    if str(site) not in sys.path:
        sys.path.insert(0, str(site))
    return site


class OfficialAITeam:
    """Booster's official AI through its own behaviour tree, with its hardware adapter re-implemented on sim time.
    Nothing of it is shipped here: it is unpacked from your Booster Studio install into $BTT_CACHE."""
    KICK_MIN_ACTIVE = 1.0       # its strategy tuning: soccer_kick_min_active_sec
    GET_UP_RETRY = 1.0
    getup_fail_p, getup_range = 0.0, (0.5, 9.0)   # S2: the official AI gets up in 0.5 to 9 s

    def __init__(self):
        install_stubs()
        _official_site()
        import py_trees
        self.py_trees = py_trees
        self.errors = 0
        self.pkg = "com_booster_default3v3ai"

    def bind(self, sim, team, backends):
        imp = importlib.import_module
        pk = self.pkg
        self.T = imp(f"{pk}.soccer_framework.types")
        self.codec = imp(f"{pk}.soccer_framework.game_state").game_control_state_from_dict
        cfg = imp(f"{pk}.soccer_framework.config").SoccerConfig(team_id=team)
        SoccerKit = imp(f"{pk}.runtime").SoccerKit
        PLAYBOOKS = imp(f"{pk}.play").PLAYBOOKS
        TeamStrategyTree = imp(f"{pk}.behavior_tree").TeamStrategyTree
        self.sim, self.team = sim, team
        self.backends = {i + 1: b for i, b in enumerate(backends)}
        self.kick_on = {i: None for i in self.backends}         # kick start time while the kick manager runs
        self.last_get_up = {i: -9.0 for i in self.backends}
        self.storage = {}
        team_self = self

        class Provider(self.T.PlayContextProvider):
            def start(self):
                pass

            def stop(self):
                pass

            def set_game_state(self, game_state):
                pass

            def get_snapshot(self):
                return team_self.snapshot()

        class Services:
            def poll_runtime_status(self, player_id, now):
                b = team_self.backends[player_id]
                return team_self.T.RobotRuntimeStatus(mode=b.mode, fall_down_state=b.fall_down_state,
                                                     fall_down_recoverable=b.fall_down_recoverable, updated_at=now)

            def trigger_get_up(self, player_id, now):
                if now - team_self.last_get_up[player_id] < team_self.GET_UP_RETRY:
                    return False
                team_self.last_get_up[player_id] = now
                team_self.backends[player_id].get_up()
                return True

            def ensure_walk_mode(self, player_id, reason):
                team_self.backends[player_id].request_mode("walk")

        with self._blackboard():
            self.kit = SoccerKit(cfg)
            self.kit.bind_robot_services(Services())
            self.tree = TeamStrategyTree(self.kit, PLAYBOOKS.create_default(self.kit), Provider(), logger=None)

    class _Swap:
        def __init__(self, outer):
            self.o = outer

        def __enter__(self):
            bb = self.o.py_trees.blackboard.Blackboard
            self.saved = bb.storage
            bb.storage = self.o.storage                         # each team keeps its own py_trees blackboard

        def __exit__(self, *a):
            self.o.py_trees.blackboard.Blackboard.storage = self.saved

    def _blackboard(self):
        return self._Swap(self)

    def snapshot(self):
        T, sim, now = self.T, self.sim, self.sim.t
        (bx, by), own, opp = team_view(sim, self.team)
        g = self.codec(sim.game_dict())
        g.last_seen_at = now
        return T.PlayContext(game_state=g,
                             teammates={i: T.RobotState(player_id=i, pose=T.Pose2D(*p), last_seen_at=now) for i, p in own.items()},
                             opponents={i: T.RobotState(player_id=i, pose=T.Pose2D(*p), last_seen_at=now) for i, p in opp.items()},
                             ball=T.BallState(x=bx, y=by, last_seen_at=now, confidence=1.0))

    def act(self, sim):
        try:
            with self._blackboard():
                self.tree.tick(now=sim.t, executor=self)
        except Exception:
            self.errors += 1
            if self.errors == 1:
                logging.getLogger("surrogate").exception("official AI tick failed")
            for pid in self.backends:
                self._stop(pid)

    def execute_team_commands(self, commands):
        T = self.T
        for pid, cmd in commands.items():
            it = cmd.intent
            if isinstance(it, T.KickIntent):
                if self.kick_on[pid] is None:
                    self.kick_on[pid] = self.sim.t
                self.backends[pid].kick(it.direction, max(1.0, min(10.0, it.power)), it.ball_x, it.ball_y)
            elif isinstance(it, T.MoveIntent):
                if self.kick_on[pid] is not None:
                    if self.sim.t - self.kick_on[pid] < self.KICK_MIN_ACTIVE:
                        continue                                # min-active debounce skips this tick's velocity
                    self.backends[pid].release_kick()
                    self.kick_on[pid] = None
                self.backends[pid].set_velocity(it.vx, it.vy, it.vyaw)
            elif isinstance(it, T.NoopIntent):
                pass
            else:
                self._stop(pid)
        return commands

    def _stop(self, pid):
        self.backends[pid].release_kick()
        self.kick_on[pid] = None
        self.backends[pid].set_velocity(0.0, 0.0, 0.0)


def make_team(spec):
    if spec == "example":
        from .example_agent import ExampleTeam
        return ExampleTeam()
    if spec == "passive":
        return PassiveTeam()
    if spec == "official":
        return OfficialAITeam()
    if spec.startswith("framework:"):
        path, _, kv = spec[len("framework:"):].partition(":")
        return FrameworkTeam(path, dict(x.split("=", 1) for x in kv.split(",")) if kv else None)
    if ":" in spec:
        mod, cls = spec.rsplit(":", 1)
        return getattr(importlib.import_module(mod), cls)()
    raise ValueError(f"unknown team spec {spec!r}: example, passive, official, framework:DIR or MODULE:CLASS")
