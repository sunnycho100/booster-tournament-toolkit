"""Where a team's two field robots stand while defending (the other team has the ball), over one or more replays.

  btt replay heatmap OUT_PREFIX TEAM REPLAY_DIR [REPLAY_DIR ...]

TEAM is a team name or externalTeamId (replays without it are skipped). Every frame is turned so TEAM defends the goal
at x -7, and mirrored so the ball's side is +y. "Defending" = the robot nearest the ball, within 0.5 m, is the other
team's. Field robots = TEAM's robots minus the one nearest its own goal. Writes OUT_PREFIX.png (two panels: ball in
TEAM's half and in the other half) and prints the share of field-robot time on the ball's side and the far side."""
import argparse
import math

from .io import attack_sign, load, side_of


def collect(dirs, team):
    H = {"their_half": [], "our_half": []}
    side_stats = {k: [0, 0] for k in H}             # [ball side, far side] field-robot frames
    used = 0
    for D in dirs:
        m, F = load(D)
        try:
            sd = side_of(m, team)
        except ValueError:
            continue
        used += 1
        s = attack_sign(F, sd)
        for f in F[::5]:                                            # every 5th frame is plenty
            bx, by = (s * v for v in f["ball"]["position"][:2])
            rs = [(r["side"] == sd, s * r["basePosition"][0], s * r["basePosition"][1]) for r in f["robots"]]
            near = min(rs, key=lambda r: math.hypot(r[1] - bx, r[2] - by))
            if math.hypot(near[1] - bx, near[2] - by) > 0.5 or near[0]:
                continue                                           # nobody on it, or TEAM has it
            mine = [r for r in rs if r[0]]
            if len(mine) < 3:
                continue
            keeper = min(mine, key=lambda r: math.hypot(r[1] + 7, r[2]))
            zone = "our_half" if bx < 0 else "their_half"
            flip = 1.0 if by >= 0 else -1.0
            for r in mine:
                if r is keeper:
                    continue
                H[zone].append((r[1], flip * r[2]))
                side_stats[zone][0 if flip * r[2] >= 0 else 1] += 1
    return H, side_stats, used


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt replay heatmap", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("team")
    ap.add_argument("replays", nargs="+")
    o = ap.parse_args(argv)
    H, side_stats, used = collect(o.replays, o.team)
    for z, (a, b) in side_stats.items():
        n = a + b
        print(f"{o.team} defending, ball in {z.replace('_', ' ')}: field robots on the ball side {a / max(n, 1):.0%}, far side "
              f"{b / max(n, 1):.0%} ({n} robot-frames, {used} games)")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(14, 5))
    for a, (z, pts) in zip(ax, H.items()):
        if pts:
            a.hist2d([p[0] for p in pts], [p[1] for p in pts], bins=[28, 18], range=[[-7, 7], [-4.5, 4.5]], cmap="magma")
        a.set_title(f"{o.team} field robots while defending, ball in {'their own' if z == 'our_half' else 'the other'} half\n"
                    "(defending goal at left, ball side is the top half)")
        a.axvline(0, color="w", lw=0.8)
        a.axhline(0, color="w", lw=0.5, ls="--")
        a.set_aspect("equal")
    plt.tight_layout()
    plt.savefig(o.out + ".png", dpi=90)
    print(o.out + ".png")


if __name__ == "__main__":
    main()
