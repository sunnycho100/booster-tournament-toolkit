"""Top-down 2D clips of chosen moments in Arena replays, each with a caption card, joined into one mp4 (needs ffmpeg).

  btt replay clip OUT.mp4 SPEC.json
  btt replay clip OUT.mp4 --replay DIR --us home --start 60 --end 80 [--title T] [--caption C] [--labels L.json]

SPEC.json: [{"replay": DIR, "us": "home"|"away", "start": 65.0, "end": 80.0, "title": "...", "caption": "...",
"lag": optional event lag in s (fitted when absent), "labels": optional btt behaviour labels output (each of the
measured team's robots gets its decision label drawn)}, ...]. start and end are game-clock seconds. Red = us,
blue = them, white = ball; numbers are the robot names' last digit. Real time at 10 fps."""
import argparse
import bisect
import json
import math
import textwrap

from .io import clock_fn, lagfit, load, touches, yaw

HL, HW, GW = 7.0, 4.5, 2.6   # half length, half width, goal width (m)


def render(out, spec):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    fig, ax = plt.subplots(figsize=(10, 7.2))
    fig.patch.set_facecolor("#1e1e1e")
    writer = FFMpegWriter(fps=10, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    cache = {}
    with writer.saving(fig, out, dpi=100):
        for s in spec:
            if s["replay"] not in cache:
                m, F = load(s["replay"])
                lag = s.get("lag")
                cache[s["replay"]] = (m, F, clock_fn(m, lagfit(F, touches(m)) if lag is None else lag))
            m, F, clk = cache[s["replay"]]
            card = "\n".join(textwrap.fill(p, 70) for p in s.get("caption", "").split("\n"))
            for _ in range(40):                                    # 4 s title card
                ax.clear(); ax.axis("off"); ax.set_facecolor("#1e1e1e")
                ax.text(0.02, 0.95, s.get("title", ""), color="white", fontsize=17, weight="bold", va="top", transform=ax.transAxes)
                ax.text(0.02, 0.85, card, color="white", fontsize=12, va="top", transform=ax.transAxes)
                writer.grab_frame()
            nxt = None
            L = json.load(open(s["labels"])) if s.get("labels") else []
            Lc = [r[0] for r in L]
            for d in F:
                c = clk(d["time"])
                if c < s["start"] or c > s["end"] or (nxt is not None and d["time"] < nxt):
                    continue
                nxt = d["time"] + 0.1
                ax.clear(); ax.set_xlim(-HL - 0.6, HL + 0.6); ax.set_ylim(-HW - 0.6, HW + 0.6); ax.set_aspect("equal")
                ax.set_facecolor("#2e7d32"); ax.set_xticks([]); ax.set_yticks([])
                ax.plot([-HL, HL, HL, -HL, -HL], [-HW, -HW, HW, HW, -HW], "w-", lw=1.5); ax.plot([0, 0], [-HW, HW], "w-", lw=1)
                ax.add_patch(plt.Circle((0, 0), 0.75, fill=False, color="w", lw=1))
                for sx in (-1, 1):
                    ax.plot([sx * HL, sx * (HL - 1.5), sx * (HL - 1.5), sx * HL], [-2.5, -2.5, 2.5, 2.5], "w-", lw=1)
                    ax.plot([sx * HL, sx * (HL - 0.6), sx * (HL - 0.6), sx * HL], [-1.5, -1.5, 1.5, 1.5], "w-", lw=0.8)
                    ax.plot([sx * HL, sx * (HL + 0.5), sx * (HL + 0.5), sx * HL], [-GW / 2, -GW / 2, GW / 2, GW / 2], "w-", lw=2.5)
                for r in d["robots"]:
                    p = r["basePosition"]; th = yaw(r["baseQuaternion"]); ours = r["side"] == s["us"]
                    ax.add_patch(plt.Circle((p[0], p[1]), 0.22, color="#e53935" if ours else "#1e88e5", zorder=3))
                    ax.plot([p[0], p[0] + 0.4 * math.cos(th)], [p[1], p[1] + 0.4 * math.sin(th)], "w-", lw=2, zorder=4)
                    lab = ""
                    if ours and L:
                        j = min(max(bisect.bisect_left(Lc, c), 0), len(L) - 1)
                        lab = " " + L[j][1].get(str(r["playerNumber"]), "")
                    ax.text(p[0] + 0.25, p[1] + 0.25, r["name"][-1] + lab, color="#ffeb3b" if lab.strip() else "white", fontsize=9, zorder=5,
                            bbox=dict(facecolor="black", alpha=0.5, edgecolor="none", pad=1) if lab.strip() else None)
                b = d["ball"]["position"]
                ax.add_patch(plt.Circle((b[0], b[1]), 0.12, color="white", ec="black", zorder=6))
                ax.set_title(f"{s.get('title', '')}   {int(c // 60)}:{c % 60:04.1f}", color="white", fontsize=13)
                writer.grab_frame()
    plt.close(fig)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt replay clip", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("spec", nargs="?")
    ap.add_argument("--replay"); ap.add_argument("--us", default="home")
    ap.add_argument("--start", type=float); ap.add_argument("--end", type=float)
    ap.add_argument("--title", default=""); ap.add_argument("--caption", default=""); ap.add_argument("--labels")
    o = ap.parse_args(argv)
    if o.spec:
        spec = json.load(open(o.spec))
    elif o.replay and o.start is not None and o.end is not None:
        spec = [dict(replay=o.replay, us=o.us, start=o.start, end=o.end, title=o.title, caption=o.caption, labels=o.labels)]
    else:
        ap.error("give SPEC.json, or --replay with --start and --end")
    print(render(o.out, spec))


if __name__ == "__main__":
    main()
