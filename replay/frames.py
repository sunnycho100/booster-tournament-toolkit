"""Print a replay's positions once a second inside game-clock windows, as text (for reading a moment closely).

  btt replay frames REPLAY_DIR START-END [START-END ...] [--lag S]

Each line: clock, game state, set play, ball (x, y), then per robot its last name digit (x, y, yaw deg, speed m/s)."""
import argparse
import math

from .io import clock_fn, lagfit, load, touches, yaw


def lines(D, windows, lag=None):
    m, F = load(D)
    off = lagfit(F, touches(m)) if lag is None else lag
    clk = clock_fn(m, off)
    ev = sorted(m['events'], key=lambda e: e['simTime'])
    last, prev, out = -9.0, {}, []
    for d in F:
        c = clk(d['time'])
        if not any(a <= c <= b for a, b in windows) or c - last < 1.0:
            continue
        last = c
        g = next((e.get('game') or {} for e in reversed(ev) if e['simTime'] + off <= d['time']), {})
        b = d['ball']['position']
        s = f"{int(c // 60)}:{c % 60:04.1f} {str(g.get('state'))[:4]} {str(g.get('setPlay') or '')[:10]:10} ball({b[0]:+.1f},{b[1]:+.1f}) |"
        for r in d['robots']:
            p = r['basePosition']; v = ''
            if r['name'] in prev:
                v = f"{math.dist(p[:2], prev[r['name']][:2]) / (d['time'] - prev['t']):.1f}"
            s += f" {r['name'][-1]}({p[0]:+.1f},{p[1]:+.1f},{math.degrees(yaw(r['baseQuaternion'])):+.0f}deg,{v})"
            prev[r['name']] = p
        prev['t'] = d['time']
        out.append(s)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt replay frames', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('replay'); ap.add_argument('windows', nargs='+', help='game-clock seconds, e.g. 60-75')
    ap.add_argument('--lag', type=float)
    o = ap.parse_args(argv)
    print('\n'.join(lines(o.replay, [tuple(map(float, w.split('-'))) for w in o.windows], o.lag)))


if __name__ == '__main__':
    main()
