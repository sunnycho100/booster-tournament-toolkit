"""Grade injector trials: one JSON line per trial, from gym.jsonl logs or match archives that contain one (stdlib only).

  btt injector grade RESULT [RESULT ...] > rows.jsonl

RESULT is a gym.jsonl file, a folder holding one somewhere below it, or a .tar.gz archive with a gym.jsonl inside.
Per trial (team 1 = robot1 to robot3, the team under test, its goal at x -7):
  goal          "for", "against" or null (only while the ball is in play: the first time it leaves, nothing after counts)
  first         robot that touched the ball first; our_touch_v = s from the trial start to our first touch (null: none)
  out           the ball left the pitch without a goal; end_ball = its last position in play
  min_goal_dist closest the ball came to the centre of our goal (m); min_ball_x its lowest x
  fell          robots whose upDot dropped under 0.5; done = the trial ran to its end (not cut off)"""
import glob
import io
import json
import math
import os
import re
import sys
import tarfile

HL = 7.0


def trials_of(lines):
    """gym.jsonl records -> {trial id: {"frames": [...], "goal": None|"for"|"against", "v_goal", "done"}}"""
    T = {}
    for r in lines:
        t = T.setdefault(r["id"], dict(frames=[], goal=None, v_goal=None, done=False))
        if "off" in r:
            t["off"] = r["off"]
        elif "ball" in r:
            t["frames"].append(r)
        elif "goal" in r:
            t["goal"], t["v_goal"] = r["goal"], r["v"]
        else:
            t["done"] = True
    return T


def team(robot):
    return 1 if int(robot[-1]) <= 3 else 2


def in_play(F):
    """The frames up to the ball leaving the pitch (in a match the referee would stop there); a goal is in play."""
    for i, f in enumerate(F):
        x, y = f["ball"][:2]
        if abs(x) > HL + 0.11 or abs(y) > 4.61:
            return F[:i + 1], abs(x) > HL + 0.11 and abs(y) < 1.3
    return F, True


def grade(t):
    F, may_score = in_play(t["frames"])
    goal = t["goal"] if may_score else None
    first = next((f for f in F if f["touch"]), None)
    toucher = min(first["touch"], key=lambda n: math.dist(first["rob"][n][:2], first["ball"][:2])) if first else None
    ours_first = next((f["v"] for f in F if any(team(n) == 1 for n in f["touch"])), None)
    return dict(goal=goal, v_goal=t["v_goal"] if goal else None, done=t["done"], first=toucher, v_first=first and first["v"],
                our_touch_v=ours_first, min_goal_dist=round(min(math.dist(f["ball"][:2], (-HL, 0.0)) for f in F), 2),
                min_ball_x=round(min(f["ball"][0] for f in F), 2), end_ball=[round(a, 2) for a in F[-1]["ball"][:2]],
                out=not may_score or (F is not t["frames"] and not goal),
                fell=sorted({n for f in F for n, q in f["rob"].items() if q[3] < 0.5}))


def logs(path):
    """(run name, gym.jsonl text) for each log in a file, folder or archive."""
    if path.endswith((".tar.gz", ".tgz", ".tar")):
        with tarfile.open(path) as tf:
            for m in tf.getmembers():
                if re.search(r"gym\.jsonl$", m.name):
                    yield os.path.basename(path).split(".")[0], io.TextIOWrapper(tf.extractfile(m), errors="replace").read()
    elif os.path.isdir(path):
        for p in sorted(glob.glob(os.path.join(path, "**", "gym.jsonl"), recursive=True)):
            yield os.path.relpath(os.path.dirname(p), path) or os.path.basename(path), open(p, errors="replace").read()
    else:
        yield os.path.basename(os.path.dirname(os.path.abspath(path))), open(path, errors="replace").read()


def rows(paths):
    for p in paths:
        for run, text in logs(p):
            T = trials_of([json.loads(line) for line in text.splitlines() if line.startswith("{")])
            for tid, t in T.items():
                if t["frames"]:
                    yield dict(run=run, id=tid, **grade(t))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    for r in rows(argv):
        print(json.dumps(r))


if __name__ == "__main__":
    main()
