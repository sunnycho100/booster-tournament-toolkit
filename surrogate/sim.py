"""Surrogate 3v3 match: point robots with the calibrated walk and kick skill, a 3D-height ball, and the referee.

Both teams run agent code through teams.py (framework agents through play(context, players, store),
the official AI through its own behaviour tree). World frame: team 1 attacks +x; each team sees team-view
coordinates (team 2 mirrored), like the real ground-truth topics.

usage: btt surrogate run HOME AWAY [--seed N] [--matches N] [--minutes M]   (teams: see teams.make_team)
"""

from __future__ import annotations

import math
import random
from collections import Counter, deque

from . import params as P

_DEFAULTS = {k: getattr(P, k) for k in dir(P) if k.isupper()}

INITIAL, READY, SET, PLAYING, FINISHED = "INITIAL", "READY", "SET", "PLAYING", "FINISHED"
NONE, THROW_IN, GOAL_KICK, CORNER = "NONE", "THROW_IN", "GOAL_KICK", "CORNER_KICK"
POSTS = [(s * P.HL, y) for s in (1, -1) for y in (P.GOAL_HW, -P.GOAL_HW)]
NETS = ([((s * P.HL, y), (s * (P.HL + P.GOAL_DEPTH), y)) for s in (1, -1) for y in (P.GOAL_HW, -P.GOAL_HW)]   # side nets
        + [((s * (P.HL + P.GOAL_DEPTH), -P.GOAL_HW), (s * (P.HL + P.GOAL_DEPTH), P.GOAL_HW)) for s in (1, -1)])  # back nets


def _closest(x, y, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    L2 = ex * ex + ey * ey
    u = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - a[0]) * ex + (y - a[1]) * ey) / L2))
    cx, cy = a[0] + u * ex, a[1] + u * ey
    return cx, cy, math.hypot(x - cx, y - cy)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Kick:
    """One SoccerKickManager episode (start .. release)."""
    __slots__ = ("dir", "power", "t0", "d0", "phi0", "first", "align", "align_dir", "cool", "strikes", "dir0", "changed", "side0",
                 "v0", "opp0", "touch_t", "miss", "path", "touch_src", "arc_side", "mid0")

    def __init__(self, t, d0, phi0):
        self.t0, self.d0, self.phi0 = t, d0, phi0
        self.dir = 0.0
        self.power = 1.0
        self.first, self.align, self.align_dir, self.cool, self.strikes = True, None, 0.0, 0.0, 0
        self.dir0, self.changed = None, False    # direction at the start of this approach; changed by over 5 deg since
        self.side0 = 1                          # +1: the target was counter-clockwise of the robot's heading at the start
        self.mid0 = False                       # the target was within 30 deg of the heading at the start (side0 a coin toss)
        self.v0, self.opp0 = 0.0, 99.0          # ball speed and nearest opponent's distance to the ball at the start
        self.touch_t = None                     # first touch of the ball in this session (a strike or a push)
        self.miss = False                       # ROLL_MISS_P: this session cannot strike while the ball still rolls
        self.path = 0.0                         # metres walked in this session
        self.touch_src = ""                     # what made the first touch: "strike" or "block"
        self.arc_side = 0                       # SKILL_ARC_R: the side it circles, kept until lined up (the real skill commits)


class Robot:
    def __init__(self, team, pid):
        self.team, self.pid = team, pid
        self.x = self.y = self.th = 0.0
        self.vx = self.vy = self.w = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.kick: Kick | None = None
        self.mode, self.fall = "walk", "normal"
        self.fall_t = self.getup_t = self.mode_t = None
        self.getup_fails = False
        self.pen_until = None
        self.pen_rule = ""
        self.trail = deque()            # (t, x, y) for the motion rules
        self.near_since = None          # ball continuously within 3 m since (M-05)
        self.violate_since = None

    @property
    def active(self):
        return self.pen_until is None

    @property
    def upright(self):
        return self.active and self.fall == "normal"


class Backend:
    """Same surface as framework/robot_backend.RobotBackend, driven by the surrogate."""

    def __init__(self, sim, robot):
        self.sim, self.r = sim, robot

    @property
    def mode(self):
        return self.r.mode

    @property
    def fall_down_state(self):
        return self.r.fall

    @property
    def fall_down_recoverable(self):
        return self.r.fall != "normal"

    def set_velocity(self, vx, vy, vyaw):
        r = self.r
        if r.kick is not None or r.mode != "walk":
            return                      # real backend ignores velocity while the kick skill owns the chassis
        r.cmd = (float(vx), float(vy), float(vyaw))

    def kick(self, direction, power, ball_x, ball_y):
        r, s = self.r, self.sim
        if r.mode != "walk" or not r.active:
            return
        if r.kick is None:
            d0 = math.hypot(s.ball[0] - r.x, s.ball[1] - r.y)
            ab = math.atan2(s.ball[1] - r.y, s.ball[0] - r.x)
            r.kick = Kick(s.t, d0, 0.0 if d0 < 0.3 else abs(wrap(r.th + direction - ab)))
            r.kick.v0 = math.hypot(s.bv[0], s.bv[1])
            r.kick.miss = (P.ROLL_MISS_P > 0 and r.kick.v0 >= P.ROLL_MISS_V and d0 >= P.ROLL_MISS_M
                           and s.rng.random() < P.ROLL_MISS_P)
            r.kick.opp0 = min((math.hypot(o.x - s.ball[0], o.y - s.ball[1]) for o in s.robots if o.team != r.team and o.active), default=99.0)
            off = wrap(float(direction))              # robot turned right (clockwise) of its target: +1; within 30 deg the
            r.kick.side0 = (1 if off > 0 else -1) if abs(off) >= math.radians(30.0) else s.rng.choice((-1, 1))   # side is a coin toss (S2)
            r.kick.mid0 = abs(off) < math.radians(30.0)
            s.stats["kick_starts"][r.team] += 1
        new = wrap(r.th + float(direction))
        if P.KICK_COMMIT and r.kick.align is not None:
            new = r.kick.dir                  # settling for the strike: the real skill keeps the direction it lined up on
        near = math.hypot(s.ball[0] - r.x, s.ball[1] - r.y) < P.KICK_CHANGE_NEAR
        if r.kick.dir0 is not None and near and abs(wrap(new - r.kick.dir0)) > math.radians(P.KICK_CHANGE_DEG):
            r.kick.changed = True             # the target flipped while the robot was already at the ball
        r.kick.dir0 = new
        r.kick.dir = new
        r.kick.power = max(1.0, min(10.0, float(power)))
        r.cmd = (0.0, 0.0, 0.0)

    def release_kick(self):
        if self.r.kick is not None:
            self.sim.end_episode(self.r)
            self.r.kick = None
            self.r.cmd = (0.0, 0.0, 0.0)

    def request_mode(self, mode):
        r = self.r
        if mode == "walk" and r.mode != "walk" and r.fall == "normal" and r.mode_t is None:
            r.mode_t = self.sim.t + P.WALK_MODE_S

    def get_up(self):
        r = self.r
        if r.fall == "fallen" and r.getup_t is None and not r.getup_fails:
            r.getup_t = r.fall_t + self.sim.rng.uniform(*r.getup_range)    # onset to upright


class Sim:
    def __init__(self, home, away, seed=0, params=None, minutes=None, log=False):
        for k, v in {**_DEFAULTS, **(params or {})}.items():   # overrides never leak into the next Sim
            assert k in _DEFAULTS, k
            setattr(P, k, v)
        self.rng = random.Random(seed)
        self.frng = random.Random(seed * 7919 + 17)                 # forced removals: own stream, same schedule for A and B
        self.wrng = random.Random(seed * 104729 + 3)               # walking sway (WALK_SWAY): its own stream
        self.t = 0.0
        self.clock = (minutes * 60.0) if minutes else P.MATCH_S
        self.robots = [Robot(1, i) for i in (1, 2, 3)] + [Robot(2, i) for i in (1, 2, 3)]
        self.backends = {id(r): Backend(self, r) for r in self.robots}
        self.ball = [0.0, 0.0, P.R_BALL]
        self.bv = [0.0, 0.0, 0.0]
        self.score = {1: 0, 2: 0}
        self.state, self.set_play, self.kicking, self.stopped = INITIAL, NONE, None, False
        self.state_t = 0.0
        self.window = 0.0               # restart / kickoff window left (secondary time)
        self.placement_until = None
        self.stable_since = None
        self.kickoff = None             # dict(team, spot, touchers, expired, free)
        self.dropped = False
        self.started = False            # the clock starts with the first kickoff
        self.last_touch = None          # (team, robot, t, ball xy)
        self.restart_taker = None       # robot that took the restart; cleared when any other robot touches the ball
        self.last_any_touch_t = 0.0
        self.open_since = 0.0           # start of open play (idle rule counts only open play)
        self.restart_open_t = 0.0
        self.flight_checked = set()
        self.last_strike = (None, -9.0)
        self.flight_v0 = 0.0            # launch speed of the current flight (block class)
        self.roll_f = 1.0               # rolling-resistance factor of the current flight (ROLL_MU, ROLL_SD)
        self.curve_k, self.curve_h, self.curve_aim = 0.0, 0.0, 0.0   # KICK_CURVE: 2b, the expected heading, the kick's aim
        self.flight_frozen = None       # fast flight: robot positions at the kick, where keepers block (KEEPER_FAST_FROZEN)
        self.events = [] if log else None
        self.cw = None                                                 # open corner watch
        self.rw = None                                                 # open throw-in or goal-kick watch (stats["rr"])
        self.stats = dict(blocks=Counter(), deflected=Counter(), pen_labels={1: Counter(), 2: Counter()}, goal_t=[], restart_delay={1: [], 2: []}, man_s=Counter(), man_goals={}, forced=Counter(), corners={1: [0, 0, 0], 2: [0, 0, 0]}, rr={1: [], 2: []}, goals=Counter(), disallowed=0, strikes=Counter(), strike_v={1: [], 2: []}, shots=Counter(),
                          restarts=Counter(), penalties=Counter(), pen_by_team=Counter(), falls=Counter(), dropped=0,
                          kickoff_expired=0, kickoffs=0, live_s=0.0, kick_starts=Counter(), episodes=[], outs_by=Counter(),
                          ball_third=Counter(), walked=Counter())
        self.teams = {1: home, 2: away}
        for tid, team in self.teams.items():
            team.bind(self, tid, [self.backends[id(r)] for r in self.robots if r.team == tid])
        for r in self.robots:
            t_ = self.teams[r.team]
            r.getup_fail_p = getattr(t_, "getup_fail_p", P.GETUP_FAIL_P)
            r.getup_range = getattr(t_, "getup_range", (P.GETUP_S, P.GETUP_S))
        self.place_initial()
        self.enter(READY, kicking=1)

    # ---------- helpers ----------
    def log(self, kind, **kw):
        if self.events is not None:
            self.events.append((round(self.t, 2), kind, kw))

    def team_robots(self, team):
        return [r for r in self.robots if r.team == team]

    def view(self, team, x, y):
        return (x, y) if team == 1 else (-x, -y)

    def view_th(self, team, th):
        return th if team == 1 else wrap(th + math.pi)

    def game_dict(self):
        def players(team):
            out = []
            for r in self.team_robots(team):
                left = 0 if r.pen_until is None else int(math.ceil(r.pen_until - self.t))
                out.append({"penalty": r.pen_rule if r.pen_until is not None else "NONE", "secsTillUnpenalised": max(0, left)})
            return out + [{"penalty": "NONE"} for _ in range(17)]
        kick = 255 if self.kicking is None else self.kicking
        return {"packetNumber": int(self.t * 30), "playersPerTeam": 3, "stopped": self.stopped, "state": self.state,
                "setPlay": self.set_play, "firstHalf": True, "kickingTeam": kick, "secsRemaining": int(math.ceil(self.clock)),
                "secondaryTime": int(math.ceil(self.window)) if (self.set_play != NONE or self.kickoff_pending()) else 0,
                "teams": [{"teamNumber": t, "score": self.score[t], "players": players(t)} for t in (1, 2)]}

    def kickoff_pending(self):
        return self.kickoff is not None and not self.kickoff["free"] and self.state == PLAYING

    # ---------- placement ----------
    def place_initial(self):
        for r in self.robots:
            s = 1 if r.team == 1 else -1
            r.x, r.y, r.th = s * (-3.0 - r.pid), s * 4.9, -s * math.pi / 2   # on the touchline like the real sim

    def penalize(self, r, rule, label=None):
        """rule is the GameController penalty name the agents parse; label is the rule id kept in the stats."""
        if not r.active:
            return
        r.pen_until, r.pen_rule = self.t + P.PENALTY_S, rule
        if r.kick is not None:
            self.end_episode(r)
        r.kick, r.cmd = None, (0.0, 0.0, 0.0)
        r.fall, r.fall_t, r.getup_t, r.mode, r.mode_t = "normal", None, None, "walk", None
        s = 1 if r.team == 1 else -1
        r.x, r.y = s * -3.5, math.copysign(P.HW + 0.6, r.y if r.y else 1.0)
        r.vx = r.vy = r.w = 0.0
        self.stats["penalties"][label or rule] += 1
        self.stats["pen_by_team"][r.team] += 1
        self.stats["pen_labels"][r.team][label or rule] += 1
        self.log("penalty", team=r.team, pid=r.pid, rule=label or rule)

    def unpenalize(self, r):
        s = 1 if r.team == 1 else -1
        r.pen_until, r.pen_rule = None, ""
        side = -1.0 if self.ball[1] > 0 else 1.0
        r.x, r.y, r.th = s * -3.5, side * (P.HW - 0.2), -side * math.pi / 2
        r.trail.clear()

    # ---------- state machine ----------
    def enter(self, state, kicking=None, set_play=NONE, stopped=False):
        if self.cw is not None:                                     # a corner ends when play next stops
            self.stats["corners"][self.cw["team"]][1] += self.cw["ok"]
            self.cw = None
        if self.rw is not None:
            self.rw_close(kicking if set_play != NONE else None)
        self.state, self.kicking, self.set_play, self.stopped = state, kicking, set_play, stopped
        self.state_t = self.t
        self.restart_taker = None
        self.stable_since = None
        for r in self.robots:
            r.trail.clear()
            r.violate_since = r.near_since = None
        self.log("state", state=state, kicking=kicking, set_play=set_play, stopped=stopped)

    def start_restart(self, kind, team, spot):
        self.stats["restarts"][kind] += 1
        self.enter(PLAYING, kicking=team, set_play=kind, stopped=True)
        if kind == CORNER:
            self.stats["corners"][team][0] += 1
            self.cw = dict(team=team, ok=False, t0=None)
        elif kind in (THROW_IN, GOAL_KICK):
            sg = 1 if team == 1 else -1
            self.rw = dict(team=team, k=kind[0], x0=round(sg * spot[0], 2), taker=None, t0=None, nxt="-", sh=0, osh=0, gf=0, ga=0, x10=None)
        self.ball[:] = [spot[0], spot[1], P.R_BALL]
        self.bv[:] = [0.0, 0.0, 0.0]
        self.placement_until = self.t + P.PLACEMENT_S
        self.window = P.RESTART_WINDOW_S
        self.restart_spot = spot
        self.kickoff = None
        for r in self.robots:
            if r.kick is not None:
                self.end_episode(r)
            r.kick = None

    def rw_close(self, next_kick=None):
        """Ends the throw-in or goal-kick watch at 10 s after the taker's kick or when play stops first: ball x (in the
        kicking team's attack direction) and the time since the kick; nxt "-" = no other touch, t0 None = never kicked;
        own 1 if the ball is still the kicking team's (its last touch, or its restart when play stopped for one)."""
        rw, self.rw = self.rw, None
        team, t0 = rw.pop("team"), rw.pop("t0")
        rw.pop("taker")
        rw["own"] = int(next_kick == team if next_kick is not None else self.last_touch is not None and self.last_touch[0] == team)
        rw["x10"] = round((1 if team == 1 else -1) * self.ball[0], 2)
        rw["dt"] = None if t0 is None else round(self.t - t0, 2)
        self.stats["rr"][team].append(rw)

    def ball_free(self, why):
        if self.set_play != NONE and self.kicking is not None:      # throw-in, corner or goal kick: open to first touch
            self.stats["restart_delay"][self.kicking].append((round(self.t - self.restart_open_t, 2), why == "expired"))
        self.set_play, self.kicking, self.window = NONE, None, 0.0
        self.open_since = self.t
        if self.cw is not None and self.cw["t0"] is None:
            self.cw["t0"] = self.t
        if self.rw is not None and self.rw["t0"] is None:
            self.rw["t0"] = self.t
        self.last_any_touch_t = max(self.last_any_touch_t, self.t)    # R-08 counts 30 s from the ball becoming free
        for r in self.robots:
            r.near_since = None
        if self.kickoff is not None and not self.kickoff["free"]:
            self.kickoff["free"] = True
            if why == "expired":
                self.kickoff["expired"] = True
                self.stats["kickoff_expired"] += 1
        self.log("ball_free", why=why)

    def pre_step(self):
        st = self.state
        if self.started and not self.stopped and st in (READY, SET, PLAYING):
            self.clock -= P.DT
            if self.clock <= 0:
                self.enter(FINISHED)
                return
        if st == READY:
            moving = any(r.active and math.hypot(r.vx, r.vy) > P.STABLE_V for r in self.robots)
            if moving:
                self.stable_since = None
            elif self.stable_since is None:
                self.stable_since = self.t
            if self.t - self.state_t > 1.0 and ((self.stable_since is not None and self.t - self.stable_since >= P.READY_STABLE_S)
                                               or self.t - self.state_t >= P.READY_MAX_S):
                self.enter(SET, kicking=self.kicking)
                self.ball[:] = [0.0, 0.0, P.R_BALL]
                self.bv[:] = [0.0, 0.0, 0.0]
                self.check_set_positions()
        elif st == SET:
            if self.t - self.state_t >= P.SET_S:
                kt = self.kicking
                self.started = True
                self.enter(PLAYING, kicking=kt)
                self.stats["kickoffs"] += kt is not None
                self.kickoff = None if kt is None else dict(team=kt, touchers=[], expired=False, free=False)
                self.open_since = self.t
                self.window = P.KICKOFF_WINDOW_S if kt is not None else 0.0
                self.last_any_touch_t = self.t
        elif st == PLAYING:
            if self.cw is not None and self.cw["t0"] is not None and self.t - self.cw["t0"] >= 10.0:
                self.cw["ok"] = True                                    # still in play 10 s after the corner's first kick
            if self.rw is not None and self.rw["t0"] is not None and self.t - self.rw["t0"] >= 10.0:
                self.rw_close()
            if self.stopped and self.placement_until is not None and self.t >= self.placement_until:
                self.stopped, self.placement_until = False, None
                self.restart_open_t = self.t
                self.log("restart_open", set_play=self.set_play)
                for r in self.robots:
                    r.trail.clear()
            elif not self.stopped and (self.set_play != NONE or self.kickoff_pending()):
                self.window -= P.DT
                if self.window <= 0:
                    self.ball_free("expired")
        for r in self.robots:
            if r.pen_until is not None and self.t >= r.pen_until and self.state != SET:
                self.unpenalize(r)

    def check_set_positions(self):
        for r in self.robots:
            if not r.active:
                continue
            x, y = self.view(r.team, r.x, r.y)
            if abs(x) > P.HL or abs(y) > P.HW:
                continue                 # S2: robots left standing off the field at SET were never penalized
            if x > 0.0 or (self.kicking != r.team and math.hypot(x, y) < P.CIRCLE_R):
                self.penalize(r, "ILLEGAL_POSITIONING", "P-01 set position")

    # ---------- main step ----------
    def step(self):
        self.pre_step()
        if self.state == FINISHED:
            return False
        for tid in (1, 2):
            self.teams[tid].act(self)
        self.move_robots()
        touches = self.move_ball()
        self.referee(touches)
        self.t += P.DT
        return True

    def run(self):
        while self.step():
            pass
        return self.result()

    def result(self):
        s = self.stats
        return dict(score=[self.score[1], self.score[2]], goals=dict(s["goals"]), disallowed=s["disallowed"], corners=s["corners"], rr=s["rr"], restart_delay=s["restart_delay"], goal_t=s["goal_t"],
                    pen_labels={t: dict(c) for t, c in s["pen_labels"].items()},
                    man_s={k: round(v, 1) for k, v in s["man_s"].items()}, man_goals={k: [v[1], v[2]] for k, v in s["man_goals"].items()},
                    forced=[s["forced"][1], s["forced"][2]],
                    strikes=[s["strikes"][1], s["strikes"][2]], shots=[s["shots"][1], s["shots"][2]],
                    kick_starts=[s["kick_starts"][1], s["kick_starts"][2]],
                    strike_v_med=[sorted(v)[len(v) // 2] if v else None for v in (s["strike_v"][1], s["strike_v"][2])],
                    restarts=dict(s["restarts"]), penalties=dict(s["penalties"]), pen_by_team=[s["pen_by_team"][1], s["pen_by_team"][2]],
                    falls=[s["falls"][1], s["falls"][2]], dropped=s["dropped"], kickoffs=s["kickoffs"], kickoff_expired=s["kickoff_expired"],
                    live_share=round(s["live_s"] / max(1e-6, self.t), 3), sim_s=round(self.t, 1), outs_by=[s["outs_by"][1], s["outs_by"][2]],
                    walked=[round(s["walked"][1], 1), round(s["walked"][2], 1)], errors=[self.teams[1].errors, self.teams[2].errors],
                    episodes=s["episodes"])

    # ---------- robots ----------
    def end_episode(self, r):
        k = r.kick
        if k is not None:
            self.stats["episodes"].append((r.team, round(k.d0, 2), round(k.phi0, 2), round(self.t - k.t0, 2), k.strikes,
                                           round(k.v0, 2), round(k.opp0, 2),
                                           -1.0 if k.touch_t is None else round(k.touch_t - k.t0, 2),
                                           round(k.path / max(self.t - k.t0, 1e-3), 2)))

    def move_robots(self):
        live = self.state == PLAYING and not self.stopped
        for r in self.robots:
            if not r.active:
                continue
            # falls and recovery (a pending fall comes from a shoot-policy kick)
            if P.POS_ONLY:
                r.fall_pending = None
            if r.fall == "normal" and getattr(r, "fall_pending", None) is not None and self.t >= r.fall_pending:
                r.fall_pending = None
                r.fall, r.fall_t, r.mode = "fallen", self.t, "damping"
                r.getup_fails = self.rng.random() < r.getup_fail_p
                if r.kick is not None:
                    self.end_episode(r)
                r.kick, r.cmd = None, (0.0, 0.0, 0.0)
                r.vx = r.vy = r.w = 0.0
                self.stats["falls"][r.team] += 1
            if r.fall == "normal":
                near = any(o is not r and o.active and math.hypot(o.x - r.x, o.y - r.y) < 0.7 for o in self.robots)
                walking = r.kick is not None or math.hypot(r.vx, r.vy) > 0.1
                rate = 0.0 if P.POS_ONLY else P.FALL_RATE_CONTACT if near else (P.FALL_RATE_ALONE if walking else 0.0)
                if self.state in (READY, PLAYING) and not self.stopped and self.rng.random() < rate * P.DT:
                    r.fall, r.fall_t, r.mode = "fallen", self.t, "damping"
                    r.getup_fails = self.rng.random() < r.getup_fail_p
                    if r.kick is not None:
                        self.end_episode(r)
                    r.kick, r.cmd = None, (0.0, 0.0, 0.0)
                    r.vx = r.vy = r.w = 0.0
                    self.stats["falls"][r.team] += 1
                    self.log("fall", team=r.team, pid=r.pid)
            elif r.getup_t is not None and self.t >= r.getup_t:
                r.fall, r.fall_t, r.getup_t, r.mode = "normal", None, None, "prepare"
            if r.mode_t is not None and self.t >= r.mode_t:
                r.mode, r.mode_t = "walk", None
            if r.fall != "normal":
                if self.t - r.fall_t >= P.FALLEN_PENALTY_S and self.state in (READY, PLAYING):
                    self.penalize(r, "INCAPABLE_ROBOT", "M-04 fallen")
                continue
            if r.kick is not None:
                self.skill_step(r)
            else:
                self.walk_step(r, *self.desired_from_cmd(r))
            ox, oy = r.x, r.y
            r.x += r.vx * P.DT
            r.y += r.vy * P.DT
            if P.WALK_SWAY and r.kick is None and r.mode == "walk":     # foot placement noise of a walking robot
                r.x += self.wrng.gauss(0.0, P.WALK_SWAY * P.DT ** 0.5)
                r.y += self.wrng.gauss(0.0, P.WALK_SWAY * P.DT ** 0.5)
            r.th = wrap(r.th + r.w * P.DT)
            r.x = max(-P.HL - 1.0, min(P.HL + 1.0, r.x))      # 1 m border around the field
            r.y = max(-P.HW - 1.0, min(P.HW + 1.0, r.y))
            r.ox, r.oy = ox, oy
            if r.kick is not None:
                r.kick.path += math.hypot(r.x - ox, r.y - oy)
            self.stats["walked"][r.team] += math.hypot(r.x - ox, r.y - oy)
        # robot-robot contact
        act = [r for r in self.robots if r.active]
        for i in range(len(act)):
            for j in range(i + 1, len(act)):
                a, b = act[i], act[j]
                dx, dy = b.x - a.x, b.y - a.y
                d = math.hypot(dx, dy)
                if d < P.ROBOT_GAP:
                    if d < 1e-6:
                        dx, dy, d = 1.0, 0.0, 1.0
                    push = 0.5 * (P.ROBOT_GAP - d) / d
                    a.x -= dx * push; a.y -= dy * push
                    b.x += dx * push; b.y += dy * push
        if P.GOAL_FRAME:
            for r in act:
                self.frame_push(r)
        for r in self.robots:
            r.trail.append((self.t, r.x, r.y))
            while r.trail and self.t - r.trail[0][0] > P.IDLE_S + 0.1:
                r.trail.popleft()

    def frame_push(self, r):
        """Goal frame against a robot: no step into a net or post, and a step along it pressed against it keeps NET_SLIDE
        of its length (real nets hold robots: S2 Arena games show a keeper and a field player pinned inside a net)."""
        ox, oy = getattr(r, "ox", r.x), getattr(r, "oy", r.y)
        for a, b in NETS:
            cx, cy, d = _closest(r.x, r.y, a, b)
            if d >= P.NET_R:
                continue
            qx, qy, do = _closest(ox, oy, a, b)
            nx, ny = ((ox - qx) / do, (oy - qy) / do) if do > 1e-9 else ((r.x - cx) / max(d, 1e-9), (r.y - cy) / max(d, 1e-9))
            sx, sy = r.x - ox, r.y - oy
            sn, st = sx * nx + sy * ny, -sx * ny + sy * nx               # step off and along the frame at the contact
            r.x = ox + max(sn, 0.0) * nx - st * P.NET_SLIDE * ny
            r.y = oy + max(sn, 0.0) * ny + st * P.NET_SLIDE * nx
            cx, cy, d = _closest(r.x, r.y, a, b)
            if d < P.NET_R:                                               # started inside the radius (a push): out radially
                ux, uy = ((r.x - cx) / d, (r.y - cy) / d) if d > 1e-9 else (nx, ny)
                r.x, r.y = cx + ux * P.NET_R, cy + uy * P.NET_R
            ox, oy = r.x, r.y

    def desired_from_cmd(self, r):
        vx, vy, w = r.cmd
        if r.mode != "walk" or self.state in (INITIAL, FINISHED):
            vx = vy = w = 0.0
        vx = max(-P.WALK_BACK, min(P.WALK_FWD, vx * P.WALK_GAIN))
        vy = max(-P.WALK_LAT, min(P.WALK_LAT, vy * (P.WALK_GAIN_LAT or P.WALK_GAIN)))
        w = max(-P.TURN_MAX, min(P.TURN_MAX, w * P.TURN_GAIN))
        c, s = math.cos(r.th), math.sin(r.th)
        return vx * c - vy * s, vx * s + vy * c, w

    def walk_step(self, r, dvx, dvy, dw):
        a = P.DT / (P.WALK_TAU + P.DT)
        ex, ey = (dvx - r.vx) * a, (dvy - r.vy) * a
        e = math.hypot(ex, ey)
        cap = P.WALK_ACC * P.DT
        if e > cap:
            ex, ey = ex * cap / e, ey * cap / e
        r.vx += ex
        r.vy += ey
        r.w += (dw - r.w) * a

    def skill_step(self, r):
        k = r.kick
        bx, by = self.ball[0], self.ball[1]
        if P.POS_ONLY:                                                # strategy view: no kick resolution
            if k.cool > 0:
                k.cool -= P.DT
                self.walk_step(r, 0.0, 0.0, 0.0)
                return
            dx, dy = bx - r.x, by - r.y
            dd = math.hypot(dx, dy)
            if dd < P.SKILL_REACH and self.ball[2] < 0.3:
                v = P.kick_speed(k.power)
                self.bv[:] = [v * math.cos(k.dir), v * math.sin(k.dir), 0.0]
                k.strikes += 1
                k.cool = P.SKILL_COOLDOWN
                if k.first:
                    k.first = False
                    self.end_first_strike(r)
                self.stats["strikes"][r.team] += 1
                self.flight_v0, self.flight_checked = v, {id(r)}
                self.last_strike = (r, self.t)
                self.touch(r)
                self.walk_step(r, 0.0, 0.0, 0.0)
                return
            sp = min(P.SKILL_SPEED, dd / 0.4)
            self.walk_step(r, dx / max(dd, 1e-6) * sp, dy / max(dd, 1e-6) * sp, 3.0 * wrap(math.atan2(dy, dx) - r.th))
            return
        if k.cool > 0:
            k.cool -= P.DT
            self.walk_step(r, 0.0, 0.0, 0.0)
            return
        if k.first and self.t - k.t0 < P.SKILL_START_S:
            self.walk_step(r, 0.0, 0.0, 0.0)
            return
        ux, uy = math.cos(k.dir), math.sin(k.dir)
        px, py = bx - ux * P.SKILL_BEHIND, by - uy * P.SKILL_BEHIND
        rx, ry = r.x - bx, r.y - by
        rd = math.hypot(rx, ry)
        tx, ty = px, py
        if P.SKILL_ARC_R > 0 and rd > 0.05:                         # the real skill circles the ball
            ang, back = math.atan2(ry, rx), math.atan2(-uy, -ux)
            off = wrap(back - ang)                                  # the shorter way round to the kick line (90% real),
            if abs(off) <= math.radians(P.SKILL_ARC_DEG):           #   chosen once and kept until lined up, so a target
                k.arc_side = 0                                      #   swinging across directly behind does not dither it
            else:
                k.arc_side = k.arc_side or (1 if off > 0 else -1)
                off = off if (off > 0) == (k.arc_side > 0) else off + k.arc_side * 2 * math.pi
            if abs(off) > math.radians(P.SKILL_ARC_DEG):
                k.align = None
                turn = max(-P.TURN_MAX, min(P.TURN_MAX, 3.0 * wrap(k.dir - r.th)))
                if rd > P.SKILL_ARC_R + 0.5:                         # far: walk onto the circle, at most 60 deg round
                    a2 = ang + math.copysign(min(abs(off), math.radians(60.0)), off)
                    tx, ty = bx + P.SKILL_ARC_R * math.cos(a2), by + P.SKILL_ARC_R * math.sin(a2)
                    dx, dy = tx - r.x, ty - r.y
                    dd = max(math.hypot(dx, dy), 1e-6)
                    sp = min(P.SKILL_SPEED if rd < P.SKILL_FAR_M else P.SKILL_FAR_SPEED, dd / 0.4)
                    self.walk_step(r, dx / dd * sp, dy / dd * sp, turn)
                    return
                step = math.copysign(min(abs(off), P.SKILL_ARC_V * 0.5 / max(rd, 0.3)), off)     # half a second ahead
                rad = rd + max(-0.25, min(0.25, P.SKILL_ARC_R - rd))
                nx, ny = bx + rad * math.cos(ang + step), by + rad * math.sin(ang + step)
                nx, ny = max(-P.HL, min(P.HL, nx)), max(-P.HW, min(P.HW, ny))   # the skill keeps to the field: the line blocks
                self.walk_step(r, (nx - r.x) / 0.5, (ny - r.y) / 0.5, turn)
                return
        elif 0.05 < rd < 1.2 and -(rx * ux + ry * uy) / rd < 0.5:        # in front of or beside the ball: walk round it
            ang = math.atan2(ry, rx)
            back = math.atan2(-uy, -ux)
            ang += math.copysign(math.radians(P.SKILL_ROUND_DEG), wrap(back - ang))
            rad = max(0.45, min(rd, 0.8))
            tx, ty = bx + rad * math.cos(ang), by + rad * math.sin(ang)
        dp = math.hypot(px - r.x, py - r.y)
        turn = max(-P.TURN_MAX, min(P.TURN_MAX, 3.0 * wrap(k.dir - r.th)))
        if dp > 0.12:
            k.align = None
            dx, dy = tx - r.x, ty - r.y
            dd = max(math.hypot(dx, dy), 1e-6)
            sp = min(P.SKILL_SPEED if rd < P.SKILL_FAR_M else P.SKILL_FAR_SPEED, dd / 0.4)
            self.walk_step(r, dx / dd * sp, dy / dd * sp, turn)
            return
        # at the stand-off point: settle, then strike
        self.walk_step(r, (px - r.x) / 0.3, (py - r.y) / 0.3, turn)
        if k.align is None:
            base = P.SKILL_SETTLE if k.first else P.SKILL_SETTLE_AGAIN
            k.align = base + P.SKILL_ALIGN_PER_RAD * abs(wrap(k.dir - r.th)) + abs(self.rng.gauss(0.0, P.SKILL_ALIGN_SD))
            k.align_dir = k.dir
            return
        if abs(wrap(k.dir - k.align_dir)) > math.radians(P.SKILL_REALIGN_DEG):
            k.align = None
            return
        k.align -= P.DT
        bspeed = math.hypot(self.bv[0], self.bv[1])
        if k.miss and bspeed >= P.ROLL_MISS_V:
            return                                                    # a missed chase: no strike until the ball stops
        if k.align <= 0 and math.hypot(bx - r.x, by - r.y) < P.SKILL_REACH and bspeed < P.SKILL_MAX_BALL_V and self.ball[2] < 0.3:
            self.strike(r, bspeed)

    def strike(self, r, bspeed):
        k = r.kick
        _, v0, bias, sd, loft = P.kick_row(k.power)
        if k.power >= P.HARD_MIN_POWER:                                # hard kicks: two modes by the start side (S2)
            bias, sd = (P.HARD_BIAS_R if k.side0 > 0 else P.HARD_BIAS_L), P.HARD_SD
        v = v0 * (1.0 + self.rng.gauss(0.0, P.KICK_SPEED_SD))
        if P.KICK_WEAK_S > 0 and k.power >= P.HARD_MIN_POWER and self.t - k.t0 < P.KICK_WEAK_S:
            v *= P.KICK_WEAK_F                                         # an early hard kick is a weak touch (real: 2.6 to 3.2 m/s)
        if k.first and k.phi0 > math.radians(P.KICK_TURN_DEG):
            sd = max(sd, P.KICK_SD_TURN)
        if k.changed and not P.KICK_COMMIT:
            sd = max(sd, P.KICK_SD_CHANGED)
        if bspeed > 0.3:
            sd = max(sd, P.KICK_SD_ROLLING)
        bias = math.radians(bias) if P.KICK_DIR_BIAS is None else P.KICK_DIR_BIAS
        curve = P.curve_ab(k.dir, r.team) if P.KICK_CURVE and 3.5 <= k.power <= 4.5 and bspeed <= 0.3 else None
        if curve:
            bias = math.atan(curve[0])                                # the real power-4 launch off the aim
        d = k.dir + bias + (self.rng.uniform(-math.pi, math.pi) if bspeed > P.KICK_ROLLING_RANDOM_V
                            else self.rng.gauss(0.0, math.radians(sd)))
        d_opp = min((math.hypot(o.x - self.ball[0], o.y - self.ball[1]) for o in self.robots if o.team != r.team and o.active),
                    default=99.0)
        if k.power < P.HARD_MIN_POWER and (P.WEAK_ROLL_P or P.WEAK_OPP_P):   # a mishit off a rolling or contested ball
            p_weak = max(P.WEAK_ROLL_P if bspeed > 0.3 else 0.0, P.WEAK_OPP_P if d_opp < 0.6 else 0.0)
            if p_weak and self.rng.random() < p_weak:
                v *= P.WEAK_F
        p_def = next((p for lim, p in P.CONTEST_BANDS if d_opp < lim), 0.0)
        if self.t - k.t0 >= P.CONTEST_AGE_S:                       # a full strike (2 s or more into the session) is rarely
            p_def *= P.CONTEST_FULL_F                              #   deflected: real 6 to 15% over 45 deg off its aim
        early = self.t - k.t0 < P.CONTEST_AGE_S
        if early and P.EARLY_DEFLECT_P > 0 and k.power >= P.HARD_MIN_POWER:
            p_def = max(p_def, P.EARLY_DEFLECT_P)                  # an early hard strike is off its aim 39 to 47% at any range
        if p_def and self.rng.random() < p_def:                     # contested strike: the kick is deflected
            d = self.rng.uniform(-math.pi, math.pi)
            v *= P.DEFLECT_V_F                                      # real deflected hard strikes leave at 2.2 to 2.6 m/s
            self.stats["deflected"][r.team] += 1
            curve = None
        vz = 0.0
        if P.LOFT_FIT and k.power > 5.0:                            # the real shoot policy's peak, by start side and ball motion
            q = P.LOFT_Q[(0 if k.mid0 else k.side0, int(bspeed >= P.LOFT_STILL_V))]
            u = self.rng.random() * (len(q) - 1)
            i = min(int(u), len(q) - 2)
            h = q[i] + (u - i) * (q[i + 1] - q[i])
            if h > P.R_BALL + 0.02:
                vz = math.sqrt(2 * P.G * (h - P.R_BALL))
        elif loft is not None:
            vz = math.sqrt(2 * P.G * self.rng.uniform(*loft))
        if k.power > 5.5 and self.rng.random() < P.KICK_FALL_P:
            r.fall_pending = self.t + self.rng.uniform(0.3, 1.5)
        self.bv[:] = [v * math.cos(d), v * math.sin(d), vz]
        self.flight_v0 = v
        self.curve_k, self.curve_h, self.curve_aim = (2.0 * curve[1], d, k.dir) if curve else (0.0, 0.0, 0.0)
        if P.ROLL_SD or P.ROLL_MU:                                  # this kick's rolling resistance (real match rolls spread)
            self.roll_f = math.exp(P.ROLL_MU + P.ROLL_SD * self.rng.gauss(0.0, 1.0))
        self.ball[2] = max(self.ball[2], P.R_BALL + 1e-3) if vz > 0 else self.ball[2]
        if k.first:
            self.end_first_strike(r)
        k.first, k.align, k.cool = False, None, P.SKILL_COOLDOWN
        k.dir0, k.changed = None, False
        k.strikes += 1
        self.stats["strikes"][r.team] += 1
        self.stats["strike_v"][r.team].append(round(v, 2))
        gx = P.HL if r.team == 1 else -P.HL
        c = math.cos(d)
        if c * (gx - self.ball[0]) > 0:
            yl = self.ball[1] + math.tan(d) * (gx - self.ball[0])
            if abs(yl) < P.GOAL_HW:
                self.stats["shots"][r.team] += 1
                rw = self.rw
                if rw is not None and rw["t0"] is not None:
                    rw["sh" if r.team == rw["team"] else "osh"] += 1
                if self.cw is not None and self.cw["team"] == r.team and self.cw["t0"] is not None:
                    self.cw["ok"] = True                                # a shot after the corner's first kick
        self.last_strike = (r, self.t)
        if k.touch_t is None:
            k.touch_src = "strike"
        self.touch(r)
        self.freeze_flight(v)
        self.log("strike", team=r.team, pid=r.pid, v=round(v, 2), dir=round(d, 2), vz=round(vz, 2), power=k.power)

    def end_first_strike(self, r):
        k = r.kick
        self.stats["episodes"].append((r.team, round(k.d0, 2), round(k.phi0, 2), round(self.t - k.t0, 2), -1,
                                       round(k.v0, 2), round(k.opp0, 2), -1.0, 0.0))

    # ---------- ball ----------
    def move_ball(self):
        touches = []
        b, v = self.ball, self.bv
        ox, oy = b[0], b[1]
        if b[2] > P.R_BALL + 1e-6 or v[2] > 0:
            b[0] += v[0] * P.DT
            b[1] += v[1] * P.DT
            b[2] += v[2] * P.DT - 0.5 * P.G * P.DT * P.DT
            v[2] -= P.G * P.DT
            if b[2] <= P.R_BALL:
                b[2] = P.R_BALL
                if v[2] < 0:
                    v[2] = -v[2] * P.BOUNCE_E
                    v[0] *= P.BOUNCE_KEEP
                    v[1] *= P.BOUNCE_KEEP
                    if v[2] < 0.5:
                        v[2] = 0.0
        else:
            s = math.hypot(v[0], v[1])
            if s > 0 and self.curve_k:
                h = math.atan2(v[1], v[0])
                if abs(math.remainder(h - self.curve_h, math.tau)) > 0.05:
                    self.curve_k = 0.0                              # touched or blocked since the kick: it rolls straight
                else:
                    self.curve_h = h = h + self.curve_k * math.cos(h - self.curve_aim) ** 3 * s * P.DT   # y'' = 2b off the aim line
                    v[0], v[1] = s * math.cos(h), s * math.sin(h)
            if s > 0:
                ns = max(0.0, s - (P.ROLL_A + P.ROLL_B * s) * self.roll_f * P.DT)
                v[0] *= ns / s
                v[1] *= ns / s
                b[0] += v[0] * P.DT
                b[1] += v[1] * P.DT
        if P.GOAL_FRAME and b[2] < P.GOAL_H:
            for px, py in POSTS:
                cx, cy, d = _closest(px, py, (ox, oy), (b[0], b[1]))
                if d < P.R_BALL + P.POST_R:
                    nx, ny = cx - px, cy - py
                    nd = math.hypot(nx, ny)
                    nx, ny = (nx / nd, ny / nd) if nd > 1e-9 else (-v[0] / max(math.hypot(v[0], v[1]), 1e-9), -v[1] / max(math.hypot(v[0], v[1]), 1e-9))
                    dot = v[0] * nx + v[1] * ny
                    if dot < 0:
                        v[0] -= (1 + P.POST_E) * dot * nx
                        v[1] -= (1 + P.POST_E) * dot * ny
                    b[0], b[1] = px + nx * (P.R_BALL + P.POST_R), py + ny * (P.R_BALL + P.POST_R)
                    self.log("post", x=round(px, 1), y=round(py, 1))
                    break
        speed = math.hypot(v[0], v[1])
        sx, sy = b[0] - ox, b[1] - oy
        L2 = sx * sx + sy * sy
        striker, st_t = self.last_strike
        for r in self.robots:
            if not r.upright:
                continue
            own_x = -P.HL if r.team == 1 else P.HL
            rx, ry = r.x, r.y
            fz = self.flight_frozen.get(id(r)) if self.flight_frozen else None
            if fz and abs(fz[0] - own_x) < P.KEEPER_ZONE[0] and abs(fz[1]) < P.KEEPER_ZONE[1]:
                rx, ry = fz                                             # a keeper meets a fast shot where it stood at the kick
            u = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((rx - ox) * sx + (ry - oy) * sy) / L2))
            cx, cy = ox + u * sx, oy + u * sy
            d = math.hypot(cx - rx, cy - ry)
            # moving ball passing a robot: block or pass (rolled once per robot per flight); keepers reach further
            keeper = abs(rx - own_x) < P.KEEPER_ZONE[0] and abs(ry) < P.KEEPER_ZONE[1]
            p0, br, bz = (P.KEEPER_P0, P.KEEPER_R, P.KEEPER_MAX_Z) if keeper else (P.BLOCK_P0, P.BLOCK_R, P.BLOCK_MAX_Z)
            if self.flight_v0 < P.SLOW_BALL_V:                     # block class by the flight's launch speed (as fitted)
                p0, br = (p0, P.SLOW_KEEPER_R) if keeper else (P.SLOW_FIELD_P0, P.SLOW_FIELD_R)
            elif self.flight_v0 < P.MED_BALL_V:
                p0, br = (p0, P.MED_KEEPER_R) if keeper else (P.MED_FIELD_P0, P.MED_FIELD_R)
            # rolled once, at the closest approach (u < 1: the ball reached or passed it this tick), as the fits assume
            if speed > P.BLOCK_MIN_V and b[2] < bz and d < br and u < 1.0 and id(r) not in self.flight_checked \
                    and not (r is striker and self.t - st_t < 0.4):
                self.flight_checked.add(id(r))
                if self.rng.random() < p0 * (1 - d / br):
                    if r.kick is not None and r.kick.touch_t is None:
                        r.kick.touch_src = "block"
                    self.stats["blocks"][r.team] += 1                  # in-flight block, by the blocker's team
                    nx, ny = cx - rx, cy - ry
                    nd = math.hypot(nx, ny)
                    if nd < 1e-6:
                        nx, ny, nd = -v[0], -v[1], speed
                    nx, ny = nx / nd, ny / nd
                    dot = v[0] * nx + v[1] * ny
                    if dot < 0:
                        v[0] -= 2 * dot * nx
                        v[1] -= 2 * dot * ny
                    keep = self.rng.uniform(0.1, 0.5)
                    v[0] *= keep; v[1] *= keep; v[2] = 0.0
                    if (P.BLOCK_AWAY > 1 or (P.BLOCK_AWAY and keeper)) and v[0] * (own_x - rx) > 0:
                        v[0] = -v[0]                                    # a grazing block no longer rolls on toward its own goal
                    b[0], b[1], b[2] = rx + nx * 0.2, ry + ny * 0.2, P.R_BALL
                    touches.append(r)
                    self.log("block", team=r.team, pid=r.pid, d=round(d, 2))
                    break
            # a walking robot pushes a slow ball
            dn = math.hypot(b[0] - rx, b[1] - ry)                     # (a keeper on a fast shot: where it stood at the kick)
            if dn < P.PUSH_R and b[2] < 0.3 and not (r.kick is not None):
                nx, ny = (b[0] - rx) / max(dn, 1e-6), (b[1] - ry) / max(dn, 1e-6)
                if P.PUSH_BLOCK_R and any(o.team != r.team and o.upright and math.hypot(o.x - b[0], o.y - b[1]) < P.PUSH_BLOCK_R
                                          and (o.x - b[0]) * nx + (o.y - b[1]) * ny > 0 for o in self.robots):
                    continue                                    # an opponent's body on the far side: the ball is wedged
                rv = r.vx * nx + r.vy * ny
                b[0], b[1] = rx + nx * P.PUSH_R, ry + ny * P.PUSH_R
                along = v[0] * nx + v[1] * ny
                if rv > 0.05 and along < P.PUSH_GAIN * rv:
                    v[0] += (P.PUSH_GAIN * rv - along) * nx
                    v[1] += (P.PUSH_GAIN * rv - along) * ny
                    touches.append(r)
                elif along < 0:
                    v[0] -= along * nx
                    v[1] -= along * ny
        return touches

    def freeze_flight(self, v):
        if P.KEEPER_FAST_FROZEN and v >= P.MED_BALL_V:
            self.flight_frozen = {id(o): (o.x, o.y) for o in self.robots}

    def touch(self, r):
        if r.kick is not None and r.kick.touch_t is None:
            r.kick.touch_t = self.t
        self.flight_frozen = None
        if r is not self.restart_taker:
            self.restart_taker = None
        rw = self.rw
        if rw is not None:
            if rw["taker"] is None:
                if r.team == rw["team"] and self.set_play != NONE:
                    rw["taker"] = r
            elif rw["nxt"] == "-" and r is not rw["taker"]:
                rw["nxt"] = "m" if r.team == rw["team"] else "o"
        self.last_touch = (r.team, r, self.t, (self.ball[0], self.ball[1]))
        self.last_any_touch_t = self.t
        self.flight_checked = {id(r)}
        ko = self.kickoff
        if ko is not None and self.state == PLAYING:
            ko["touchers"].append((r, (self.ball[0], self.ball[1])))

    # ---------- referee ----------
    def referee(self, touches):
        if self.state != PLAYING:
            if self.state == SET:
                self.motion_rule(P.SET_MOVE_M, 1.0, 1.0, "MOTION_IN_SET", "M-01 moved in SET")
            return
        for r in touches:
            self.touch(r)
        restart_pending = self.set_play != NONE and not self.stopped
        kickoff_pending = self.kickoff_pending()
        if self.stopped:
            self.stopped_rule()
            return
        self.stats["live_s"] += P.DT
        self.stats["man_s"][self.man_state()] += P.DT
        for t, rate, dbl in ((1, P.FORCED_T1_PER_MIN, P.FORCED_T1_DOUBLE_P), (2, P.FORCED_T2_PER_MIN, P.FORCED_T2_DOUBLE_P)):
            if rate > 0 and self.frng.random() < rate / 60.0 * P.DT:
                up = [r for r in self.robots if r.team == t and r.active]
                k = 2 if self.frng.random() < dbl else 1
                for r in self.frng.sample(up, max(0, min(k, len(up) - 1))):
                    self.stats["forced"][t] += 1
                    self.penalize(r, "ILLEGAL_POSITIONING", "forced")
        bx3 = self.ball[0]
        self.stats["ball_third"]["att1" if bx3 > 2.33 else "att2" if bx3 < -2.33 else "mid"] += 1
        all_t = touches + ([self.last_strike[0]] if self.last_strike[1] == self.t else [])
        if restart_pending or kickoff_pending:
            kt = self.kicking
            for r in all_t:
                if r.team != kt:
                    self.penalize(r, "ILLEGAL_POSITIONING", "R-06 defender touched first")
                    self.ball[:] = [*self.restart_spot, P.R_BALL] if restart_pending else [0.0, 0.0, P.R_BALL]
                    self.bv[:] = [0.0, 0.0, 0.0]
                    return
            if any(r.team == kt for r in all_t):
                bx, by = self.restart_spot if restart_pending else (self.ball[0], self.ball[1])   # judged at ball free,
                for o in self.robots:              # from the spot (the kick has moved the ball one tick); R-07: defenders
                    d = math.hypot(o.x - bx, o.y - by)    # inside 1.45 m when the taker touches, unless moving away (0.5 s)
                    if o.active and o.team != kt and d < P.RESTART_KEEP - 0.05:
                        old = next((q for q in o.trail if self.t - q[0] <= 0.5), None)
                        if old is None or math.hypot(old[1] - bx, old[2] - by) >= d:
                            self.penalize(o, "ILLEGAL_POSITIONING", "R-07 inside 1.45 m at the restart kick")
                if restart_pending and self.set_play != CORNER:   # throw-in, goal kick: indirect (online referee); corners direct
                    self.restart_taker = next(r for r in all_t if r.team == kt)
                self.ball_free("touch")
            elif kickoff_pending:                   # restarts have no continuous distance rule in S2 (judged at ball free)
                self.keepaway_rule(kt)
        # goal or out
        b = self.ball
        if abs(b[0]) > P.HL + P.R_BALL:
            if abs(b[1]) < P.GOAL_HW and b[2] < P.GOAL_H:
                self.goal(1 if b[0] > 0 else 2)
            else:
                defending = 2 if b[0] > 0 else 1
                lt = self.last_touch[0] if self.last_touch else defending
                self.stats["outs_by"][lt] += 1
                sx = 1 if b[0] > 0 else -1
                sy = 1 if b[1] >= 0 else -1
                if lt == defending:
                    self.start_restart(CORNER, 3 - defending, (sx * P.CORNER_SPOT[0], sy * P.CORNER_SPOT[1]))
                else:
                    self.start_restart(GOAL_KICK, defending, (sx * P.GOAL_KICK_SPOT[0], sy * P.GOAL_KICK_SPOT[1]))
            return
        if abs(b[1]) > P.HW + P.R_BALL:
            lt = self.last_touch[0] if self.last_touch else 1
            self.stats["outs_by"][lt] += 1
            x = max(-P.HL + 0.5, min(P.HL - 0.5, b[0]))
            self.start_restart(THROW_IN, 3 - lt, (x, math.copysign(P.THROW_IN_Y, b[1])))
            return
        if self.set_play == NONE and not self.kickoff_pending() and self.t - self.last_any_touch_t > P.STUCK_S:
            self.stats["dropped"] += 1
            self.dropped = True
            self.log("dropped_ball")
            self.enter(READY, kicking=None)
            return
        if self.set_play == NONE and not self.kickoff_pending():
            self.idle_rule()

    def goal(self, team):
        ko = self.kickoff
        lt = self.last_touch
        valid = True
        if ko is not None and ko["team"] == team and not ko["expired"]:
            robots = {id(r) for r, _ in ko["touchers"]}
            if len(robots) < 2:
                spot_d = math.hypot(*ko["touchers"][-1][1]) if ko["touchers"] else 0.0
                valid = spot_d > P.KICKOFF_SOLO_M
        if valid and P.THROW_IN_INDIRECT and self.restart_taker is not None and self.restart_taker.team == team:
            # nobody but the restart taker touched it since the restart: no goal, goal kick to the defenders
            self.stats["disallowed"] += 1
            self.log("goal_disallowed", team=team, why="indirect")
            defending = 3 - team
            sx = 1 if self.ball[0] > 0 else -1
            sy = 1 if self.ball[1] >= 0 else -1
            self.start_restart(GOAL_KICK, defending, (sx * P.GOAL_KICK_SPOT[0], sy * P.GOAL_KICK_SPOT[1]))
            return
        if not valid:
            self.stats["disallowed"] += 1
            self.log("goal_disallowed", team=team)
            self.enter(READY, kicking=ko["team"])
            return
        self.score[team] += 1
        self.stats["goals"][team] += 1
        if self.cw is not None and self.cw["team"] == team and self.cw["t0"] is not None and self.t - self.cw["t0"] < 10.0:
            self.stats["corners"][team][2] += 1                     # corner goal: within 10 s of the corner's first kick
        if self.rw is not None and self.rw["t0"] is not None:
            self.rw["gf" if team == self.rw["team"] else "ga"] += 1
        self.stats["man_goals"].setdefault(self.man_state(), Counter())[team] += 1
        self.stats["goal_t"].append((round(self.t, 2), team))
        self.log("goal", team=team, score=dict(self.score))
        self.enter(READY, kicking=3 - team)

    def man_state(self):
        """Robots on the field (not penalized) per team, '3v2' = team 1 has 3, team 2 has 2."""
        return "%dv%d" % tuple(sum(r.active for r in self.robots if r.team == t) for t in (1, 2))

    def keepaway_rule(self, kt):
        """P-02 at kickoffs: defenders outside the centre circle and in their own half until the first touch."""
        for o in self.robots:
            if not o.active or o.team == kt:
                continue
            x, y = self.view(o.team, o.x, o.y)
            bad = math.hypot(x, y) < P.CIRCLE_R - 0.05 or x > 0.05
            if bad:
                if o.violate_since is None:
                    o.violate_since = self.t
                elif self.t - o.violate_since > 0.5:
                    self.penalize(o, "ILLEGAL_POSITIONING", "P-02 kickoff position")
            else:
                o.violate_since = None

    def path_len(self, r, horizon):
        pts = [p for p in r.trail if self.t - p[0] <= horizon]
        return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pts, pts[1:])), (pts[-1][0] - pts[0][0]) if pts else 0.0

    def stopped_rule(self):
        """S2 referee (stopped_motion.py): motion in the first STOP_GRACE_S of a stop is ignored; after it, a robot whose path
        or largest excursion within the last 2 s (counted from the grace's end) exceeds STOP_MOVE_M is penalized. Partial
        windows count, so it can fire inside a 3 s placement."""
        t0 = self.state_t + P.STOP_GRACE_S
        if self.t < t0:
            return
        for r in self.robots:
            if r.upright:
                pts = [q for q in r.trail if q[0] >= max(t0, self.t - 2.0)]
                if len(pts) < 2:
                    continue
                L = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pts, pts[1:]))
                ex = max(math.hypot(q[1] - pts[0][1], q[2] - pts[0][2]) for q in pts)
                if max(L, ex) > P.STOP_MOVE_M:
                    self.penalize(r, "MOTION_IN_SET", "M-02 moved while stopped")

    def motion_rule(self, limit, horizon, grace, rule, label):
        if self.t - self.state_t < grace + horizon:   # grace length is undefined in the rules; braking happens inside it
            return
        for r in self.robots:
            if r.upright:
                L, span = self.path_len(r, horizon)
                if span >= horizon - 0.05 and L > limit:
                    self.penalize(r, rule, label)

    def idle_rule(self):
        for r in self.robots:
            if not r.upright or math.hypot(r.x - self.ball[0], r.y - self.ball[1]) > P.IDLE_BALL:
                r.near_since = None
                continue
            if r.near_since is None:
                r.near_since = max(self.t, self.open_since)
            if self.t - r.near_since < P.IDLE_S:
                continue
            L, span = self.path_len(r, P.IDLE_S)
            if span >= P.IDLE_S - 0.05 and L < P.IDLE_PATH and r.kick is None:
                self.penalize(r, "LOCAL_GAME_STUCK", "M-05 idle near the ball")
