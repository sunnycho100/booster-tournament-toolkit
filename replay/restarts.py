"""How teams take their own restarts (kickoff, throw-in, goal kick, corner), from btt replay events JSON files.

  btt replay restarts OUT.md LABEL=EVENTS_JSON_GLOB [LABEL=EVENTS_JSON_GLOB ...]

Per label and restart kind: count, kickoff option (C carry, T tap, W wide pass), kickoffs right after conceding,
median delay, median power, receiver distance, and the outcome rates (first other touch ours, kept 5 s, chance: a shot
or goal within 10 s). The team measured is the one each events file was made for (its --us)."""
import argparse
import collections
import glob
import json
import math
import statistics


def med(v): return round(statistics.median(v), 2) if v else None


def rows(paths):
    for p in paths:
        try:
            d = json.load(open(p))
        except (OSError, ValueError):
            continue
        goals = sorted((g.get('t', 0), g.get('by')) for g in d.get('goals', []) if g.get('kind') == 'goal')
        for r in d.get('restarts', []):
            if r.get('who') != 'us' or not r.get('taken'): continue
            after_conceded = any(w == 'them' and 0 < r['t'] - t < 60 for t, w in goals) and r['kind'] == 'kickoff'
            nt = r.get('next_other_touch') or {}
            o10 = str(r.get('out10') or '')
            tgt = r.get('target'); ak = r.get('at_kick') or {}
            rd = math.dist(ak[tgt], ak['ball']) if tgt in ak and 'ball' in ak else None
            yield dict(kind=r['kind'], option=r.get('option') or '-', after_conceded=after_conceded, delay=r.get('delay'),
                       power=r.get('power'), intent=r.get('intent'), recv_d=rd, first_ours=nt.get('who') == 'us',
                       kept5=r.get('out5') == 'kept', chance=('goal for' in o10) or ('shot' in o10))


def table(specs):
    lines = ['| label | restart | n | options | after conceding | delay s | power | receiver m | first touch ours | kept 5 s | chance 10 s |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for spec in specs:
        label, pat = spec.split('=', 1)
        R = list(rows(sorted(glob.glob(pat))))
        for kind in ('kickoff', 'throw in', 'goal kick', 'corner kick'):
            k = [r for r in R if r['kind'] == kind]
            if not k: continue
            opt = collections.Counter(r['option'] for r in k)
            ac = collections.Counter(r['option'] for r in k if r['after_conceded'])
            pct = lambda key: f"{100 * sum(r[key] for r in k) / len(k):.0f}%"
            lines.append(f"| {label} | {kind} | {len(k)} | {dict(opt) if kind == 'kickoff' else '-'} | {dict(ac) if kind == 'kickoff' else '-'} | "
                         f"{med([r['delay'] for r in k if r['delay'] is not None])} | {med([r['power'] for r in k if r['power'] is not None])} | "
                         f"{med([r['recv_d'] for r in k if r['recv_d'] is not None])} | {pct('first_ours')} | {pct('kept5')} | {pct('chance')} |")
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt replay restarts', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('specs', nargs='+')
    o = ap.parse_args(argv)
    lines = table(o.specs)
    open(o.out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
