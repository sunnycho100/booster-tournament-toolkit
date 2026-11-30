"""Top-down field drawing shared by the PNG snapshots and the surrogate's match view (matplotlib)."""
import math

HL, HW, GOAL_W = 7.0, 4.5, 2.6


def field(fig, rect, keys):
    """A field in fig at rect with a dot, heading tick, trail and label per robot key (team, pid). Returns (ax, draw):
    draw(frames, k) draws frames[k] with trails from the frames before it. A frame is {"ball": (x, y), "rob": [(team,
    pid, x, y, yaw, label, on_field)]}; team 1 is red, team 2 blue. draw(None, 0) hides robots and ball."""
    import matplotlib.pyplot as plt
    ax = fig.add_axes(rect)
    ax.add_patch(plt.Rectangle((-HL - 0.7, -HW - 0.5), 2 * HL + 1.4, 2 * HW + 1.0, color="#2f7d32", zorder=0))
    line = dict(color="white", lw=1.2)
    ax.plot([-HL, HL, HL, -HL, -HL], [-HW, -HW, HW, HW, -HW], **line)
    ax.plot([0, 0], [-HW, HW], **line)
    ax.add_patch(plt.Circle((0, 0), 1.5, fill=False, **line))
    for s in (-1, 1):
        ax.plot([s * HL, s * (HL - 3), s * (HL - 3), s * HL], [-3, -3, 3, 3], **line)
        ax.plot([s * HL, s * (HL + 0.6), s * (HL + 0.6), s * HL], [-GOAL_W / 2, -GOAL_W / 2, GOAL_W / 2, GOAL_W / 2], color="white", lw=2)
    ax.set_xlim(-HL - 0.7, HL + 0.7)
    ax.set_ylim(-HW - 0.5, HW + 0.5)
    ax.set_aspect("equal")
    ax.axis("off")
    col = {1: "#e53935", 2: "#1e88e5"}
    dots = {k: ax.scatter([], [], s=170, c=col[k[0]], edgecolors="white", linewidths=1, zorder=3) for k in keys}
    ticks = {k: ax.plot([], [], color="white", lw=2, zorder=4)[0] for k in keys}
    trails = {k: ax.plot([], [], color=col[k[0]], lw=1.5, alpha=0.6, zorder=2)[0] for k in keys}
    labels = {k: ax.text(0, 0, "", color="white", fontsize=8, zorder=5) for k in keys}
    ball = ax.scatter([], [], s=60, c="white", edgecolors="black", zorder=6)
    btrail = ax.plot([], [], color="white", lw=1, alpha=0.5, zorder=2)[0]
    nan = [[float("nan"), float("nan")]]

    def draw(frames, k):
        if frames is None:
            for key in keys:
                dots[key].set_offsets(nan)
                ticks[key].set_data([], [])
                trails[key].set_data([], [])
                labels[key].set_position((99, 99))
            ball.set_offsets(nan)
            btrail.set_data([], [])
            return
        f = frames[k]
        for r in f["rob"]:
            key = (r[0], r[1])
            x, y, th = r[2], r[3], r[4]
            dots[key].set_offsets([[x, y]] if r[6] else nan)
            ticks[key].set_data(([x, x + 0.4 * math.cos(th)], [y, y + 0.4 * math.sin(th)]) if r[6] else ([], []))
            hist = [(q[2], q[3]) for g in frames[max(0, k - 20):k + 1] for q in g["rob"] if (q[0], q[1]) == key and q[6]]
            trails[key].set_data([p[0] for p in hist], [p[1] for p in hist])
            labels[key].set_position((x + 0.25, y + 0.25) if r[6] else (99, 99))
            labels[key].set_text(f"{r[1]} {r[5][:18]}")
        ball.set_offsets([list(f["ball"])])
        bh = [g["ball"] for g in frames[max(0, k - 30):k + 1]]
        btrail.set_data([p[0] for p in bh], [p[1] for p in bh])
    return ax, draw
