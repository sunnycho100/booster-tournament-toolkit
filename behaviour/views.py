"""A replay as one team sees it, frame by frame: what an agent's play() would get as input in that real moment.

The measured team always attacks +x (positions mirrored when it attacks -x). Game state, score and penalties come from
the referee log on the referee clock (btt.replay.io.lagfit), GC_LAG after each event, as agents see them (2 Hz game
controller packets: 0 to 0.5 s, median 0.18 s). Falls come from upDot: down under 0.5, up again FALL_TAIL after it is
back over 0.8 (get-up plus the walk-mode switch). Kickoff is set play NONE, as the real game controller sends it."""
import math

from btt.replay.io import attack_sign, lagfit, load, touches, wrap, yaw

GC_LAG = 0.2
FALL_TAIL = 2.0


def views(D, me, gc_lag=GC_LAG, fall_tail=FALL_TAIL, frames=None):
    """[dict(t, side, game, ball, ours {pn: (x, y, yaw)}, theirs, down set, pen_us set, pen_them set)], from the opening
    READY on. t is referee time (event simTime). game holds state, setPlay, kickingSide, stopped, secondaryTime and
    score (ours, theirs)."""
    m, Fr = frames or load(D)
    ev = sorted(m["events"], key=lambda e: e["simTime"])
    off = lagfit(Fr, touches(m))
    s = attack_sign(Fr, me)
    turn = 0.0 if s > 0 else math.pi
    states = [(e["simTime"] + gc_lag, e["game"]) for e in ev if e["type"] in ("state_changed", "match_started", "match_finished") and e.get("game")]
    goals = [(e["simTime"] + gc_lag, e["actor"]["side"] == me) for e in ev if e["type"] == "goal" and e.get("actor")]
    pens = [(e["simTime"] + gc_lag, e["type"] == "penalty_started", (e["actor"]["side"], e["actor"].get("playerNumber")))
            for e in ev if e["type"] in ("penalty_started", "penalty_complete") and e.get("actor")]
    out, down, k, j, pen, n, sc, rose = [], set(), 0, 0, set(), 0, [0, 0], {}
    for f in Fr:
        t = f["time"] - off
        while k < len(states) and states[k][0] <= t:
            k += 1
        while n < len(goals) and goals[n][0] <= t:
            sc[0 if goals[n][1] else 1] += 1
            n += 1
        while j < len(pens) and pens[j][0] <= t:
            (pen.add if pens[j][1] else pen.discard)(pens[j][2])
            j += 1
        if k == 0:
            continue
        ours, theirs = {}, {}
        for r in f["robots"]:
            p = (s * r["basePosition"][0], s * r["basePosition"][1], wrap(yaw(r["baseQuaternion"]) + turn))
            if r["side"] == me:
                ours[r["playerNumber"]] = p
                u = r.get("upDot", 1.0)
                if u < 0.5:
                    down.add(r["playerNumber"])
                    rose.pop(r["playerNumber"], None)
                elif u > 0.8 and t - rose.setdefault(r["playerNumber"], t) >= fall_tail:
                    down.discard(r["playerNumber"])
            else:
                theirs[r["playerNumber"]] = p
        bx, by = f["ball"]["position"][:2]
        out.append(dict(t=t, side=me, game=dict(states[k - 1][1], score=tuple(sc)), ball=(s * bx, s * by), ours=ours, theirs=theirs,
                        down=set(down), pen_us={pn for sd, pn in pen if sd == me}, pen_them={pn for sd, pn in pen if sd != me}))
    return out
