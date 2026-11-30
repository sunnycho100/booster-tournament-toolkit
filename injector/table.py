"""Outcome rates of graded injector trials, one row per scene and variant (and a total per variant).

  btt injector table rows.jsonl [rows.jsonl ...] [--by variant|scene] [--json]

Cut-off trials (not done and no goal) are left out. Columns: n trials, goals against and for, ball out, our robot touched
first, median s to our first touch, any robot of ours fell. Rates are percentages of n."""
import argparse
import collections
import json
import statistics


def summarise(rows):
    used = [r for r in rows if r["done"] or r["goal"]]
    G = collections.defaultdict(list)
    for r in used:
        key, var, _ = r["id"].split("|")
        G[key, var].append(r)
        G["ALL", var].append(r)
    out = []
    for (key, var), rs in sorted(G.items(), key=lambda kv: (kv[0][0] == "ALL", kv[0])):
        n = len(rs)
        pct = lambda f: round(100.0 * sum(1 for r in rs if f(r)) / n, 1)
        tv = [r["our_touch_v"] for r in rs if r["our_touch_v"] is not None]
        out.append(dict(scene=key, variant=var, n=n, goal_against=pct(lambda r: r["goal"] == "against"),
                        goal_for=pct(lambda r: r["goal"] == "for"), out=pct(lambda r: r["out"]),
                        ours_first=pct(lambda r: r["first"] is not None and int(r["first"][-1]) <= 3),
                        touch_s=round(statistics.median(tv), 2) if tv else None,
                        fell=pct(lambda r: any(int(n_[-1]) <= 3 for n_ in r["fell"]))))
    return out, len(rows) - len(used)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt injector table", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rows", nargs="+")
    ap.add_argument("--json", action="store_true")
    o = ap.parse_args(argv)
    rows = [json.loads(line) for p in o.rows for line in open(p) if line.strip()]
    S, dropped = summarise(rows)
    if o.json:
        print(json.dumps(S, indent=1))
        return
    print(f"{len(rows)} trials, {dropped} cut off and left out\n")
    cols = ("scene", "variant", "n", "goal_against", "goal_for", "out", "ours_first", "touch_s", "fell")
    print("| " + " | ".join(cols) + " |\n|" + "---|" * len(cols))
    for s in S:
        print("| " + " | ".join(str(s[c]) for c in cols) + " |")


if __name__ == "__main__":
    main()
