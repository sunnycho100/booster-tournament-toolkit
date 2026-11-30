"""An agent's decision per robot per frame on a real replay, open loop.

  btt behaviour labels ADAPTER REPLAY_DIR SIDE OUT.json [START-END ...]

ADAPTER: example, framework:DIR or MODULE:CLASS (btt.behaviour.adapter). SIDE: home, away, a team name or an
externalTeamId; that team's robots are the ones the agent plays. Writes [[game_clock_s, {player number: label}], ...]
for the READY, SET and PLAYING frames inside the game-clock windows (all of them without windows). An exception out
of the agent is stored as {"err": ExceptionName}. Open loop: the world is the replay's, so each label is what the
agent would decide in that real situation; it matches what ran only when the agent is the code that played."""
import argparse
import json

from btt.replay.io import clock_fn, lagfit, load, side_of, touches

from .adapter import load_adapter
from .labelmap import fmt
from .views import views


def label_rows(adapter, D, side, windows=()):
    m, F = load(D)
    side = side_of(m, side)
    clk = clock_fn(m, 0.0)                  # views() already runs on referee time
    adapter.reset()
    rows = []
    for v in views(D, side, frames=(m, F)):
        if v['game'].get('state') not in ('ready', 'set', 'playing'):
            continue
        c = clk(v['t'])
        try:
            out = adapter.step(v)
        except Exception as exc:            # recorded: the review needs to know
            rows.append([round(c, 2), {'err': type(exc).__name__}])
            continue
        if windows and not any(a <= c <= b for a, b in windows):
            continue
        rows.append([round(c, 2), {str(pn): fmt(lab, kick) for pn, (lab, kick) in sorted(out.items())}])
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt behaviour labels', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('adapter'); ap.add_argument('replay'); ap.add_argument('side'); ap.add_argument('out')
    ap.add_argument('windows', nargs='*')
    o = ap.parse_args(argv)
    rows = label_rows(load_adapter(o.adapter), o.replay, o.side, [tuple(map(float, w.split('-'))) for w in o.windows])
    json.dump(rows, open(o.out, 'w'), ensure_ascii=False)
    print(o.out, len(rows), 'frames')


if __name__ == '__main__':
    main()
