"""A deliberately small example team for the surrogate (and a template for your own MODULE:CLASS team).

Robot 1 keeps goal on the line, the field robot nearer the ball kicks it at the goal (power 8 inside 5 m, else a
power-4 roll forward), the other one follows 2 m behind the ball. It keeps still whenever moving would draw a penalty
(SET, a stopped game, the other team's restart or kickoff). Coordinates are the team's own frame: it attacks +x."""
import math

from . import sim as S
from .teams import team_view

HL = 7.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class ExampleTeam:
    errors = 0

    def bind(self, sim, team, backends):
        self.team, self.b = team, {i + 1: b for i, b in enumerate(backends)}
        self.kicking = set()

    def go(self, pid, pose, tx, ty, face, speed=0.8):
        x, y, th = pose
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        k = 0.0 if d < 0.1 else min(speed, d) / d
        vx, vy = (math.cos(th) * dx + math.sin(th) * dy) * k, (-math.sin(th) * dx + math.cos(th) * dy) * k
        self.release(pid)
        self.b[pid].set_velocity(vx, vy, max(-1.0, min(1.0, 2.0 * wrap(face - th))))

    def release(self, pid):
        if pid in self.kicking:
            self.b[pid].release_kick()
            self.kicking.discard(pid)

    def hold(self):
        for pid in self.b:
            self.release(pid)
            self.b[pid].set_velocity(0.0, 0.0, 0.0)

    def act(self, sim):
        (bx, by), own, _ = team_view(sim, self.team)
        for pid, b in self.b.items():
            if b.fall_down_state != "normal":
                b.get_up()
            elif b.mode != "walk":
                b.request_mode("walk")
        theirs = sim.kicking is not None and sim.kicking != self.team
        if sim.state == S.READY:
            ours = sim.kicking == self.team
            spots = {1: (-6.5, 0.0), 2: (-0.4, 0.0) if ours else (-2.0, 0.5), 3: (-2.5, -1.5)}
            for pid, pose in own.items():
                self.go(pid, pose, *spots[pid], face=0.0)
            return
        if sim.state != S.PLAYING or sim.stopped:
            self.hold()
            return
        if theirs and (sim.set_play != S.NONE or sim.kickoff_pending()):    # their restart: 2 m off the ball, else still
            self.hold()
            for pid, (x, y, th) in own.items():
                d = math.dist((x, y), (bx, by))
                if d < 1.8:
                    ux, uy = ((x - bx) / d, (y - by) / d) if d > 1e-6 else (-1.0, 0.0)
                    self.go(pid, (x, y, th), bx + 2.0 * ux, by + 2.0 * uy, th)
            return
        field = sorted((p for p in own if p != 1), key=lambda p: math.dist(own[p][:2], (bx, by)))
        attacker, support = field[0], field[1] if len(field) > 1 else None
        for pid, pose in own.items():
            face = math.atan2(by - pose[1], bx - pose[0])
            if pid == attacker:
                aim = math.atan2(-by, HL - bx)
                self.b[pid].kick(wrap(aim - pose[2]), 8.0 if math.hypot(HL - bx, by) < 5.0 else 4.0, bx, by)
                self.kicking.add(pid)
            elif pid == 1:
                if bx < -5.0 and math.dist(pose[:2], (bx, by)) < 1.5:
                    aim = math.atan2(math.copysign(3.0, by or 1.0) - by, -bx)   # clear up and wide
                    self.b[pid].kick(wrap(aim - pose[2]), 6.0, bx, by)
                    self.kicking.add(pid)
                else:
                    self.go(pid, pose, -6.5, max(-0.8, min(0.8, 0.4 * by)), face)
            elif pid == support:
                self.go(pid, pose, max(-6.0, bx - 2.0), max(-4.0, min(4.0, -0.5 * by)), face)
