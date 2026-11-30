"""Full surrogate matches between two teams, A and B, alternating ends (A is home in even matches).

  btt surrogate run A B [--matches 2] [--minutes 10] [--seed 0] [--param KEY=VALUE ...] [--procs 1] [--events]

A and B are team specs (btt.surrogate.teams.make_team): example, passive, official, framework:DIR, MODULE:CLASS.
Prints one JSON line per match (score from A's side first, shots, strikes, penalties by rule, restarts, falls,
live share, wall time), then the mean goal difference for A with its standard error. --param overrides a constant of
btt.surrogate.params for every match (e.g. --param KICK_COMMIT=0). --events prints the sim's event log (goals,
restarts, penalties) under each match. A 10-minute match takes about 10 to 60 s of one CPU depending on the teams;
use --procs on a machine with spare cores."""
import argparse
import json
import math
import statistics
import time
from concurrent.futures import ProcessPoolExecutor

from .sim import Sim
from .teams import make_team


def one(job):
    a, b, seed, minutes, params, events = job
    t0 = time.time()
    swap = seed % 2 == 1
    home, away = (make_team(b), make_team(a)) if swap else (make_team(a), make_team(b))
    sim = Sim(home, away, seed=seed, minutes=minutes, params=params, log=events)
    r = sim.run()
    r.pop("episodes")
    flip = lambda v: v[::-1] if swap and isinstance(v, list) and len(v) == 2 else v
    out = dict(seed=seed, a_home=not swap, **{k: flip(v) for k, v in r.items() if k in ("score", "shots", "strikes", "pen_by_team", "falls", "errors")},
               penalties=r["penalties"], restarts=r["restarts"], live_share=r["live_share"], wall_s=round(time.time() - t0, 1))
    if events:
        out["events"] = [e for e in sim.events if e[1] in ("goal", "goal_disallowed", "penalty", "state", "dropped_ball")]
    return out


def play(a, b, matches=2, minutes=10.0, seed=0, params=None, procs=1, events=False):
    jobs = [(a, b, seed + i, minutes, params or {}, events) for i in range(matches)]
    if procs > 1:
        with ProcessPoolExecutor(procs) as ex:
            return list(ex.map(one, jobs))
    return [one(j) for j in jobs]


def value(v):
    try:
        return int(v) if v.lstrip("-").isdigit() else float(v)
    except ValueError:
        return v


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt surrogate run", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("a"); ap.add_argument("b")
    ap.add_argument("--matches", type=int, default=2)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--param", action="append", default=[])
    ap.add_argument("--procs", type=int, default=1)
    ap.add_argument("--events", action="store_true")
    o = ap.parse_args(argv)
    params = {k: value(v) for k, v in (p.split("=", 1) for p in o.param)}
    R = play(o.a, o.b, o.matches, o.minutes, o.seed, params, o.procs, o.events)
    for r in R:
        ev = r.pop("events", None)
        print(json.dumps(r))
        for e in ev or []:
            print("   ", e)
    gd = [r["score"][0] - r["score"][1] for r in R]
    se = statistics.stdev(gd) / math.sqrt(len(gd)) if len(gd) > 1 else float("nan")
    print(f"{o.a} vs {o.b}: {len(R)} matches, goal difference {statistics.mean(gd):+.2f} (se {se:.2f}), "
          f"W-D-L {sum(g > 0 for g in gd)}-{sum(g == 0 for g in gd)}-{sum(g < 0 for g in gd)}")


if __name__ == "__main__":
    main()
