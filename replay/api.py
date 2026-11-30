"""Booster Champion public match API and replay CDN (no sign-in).

  btt replay list [--player-id ID] [--page-size 20] [--all-states]
  btt replay fetch MATCH_ID|latest [--out replays] [--player-id ID]

list prints one finished match per line: match id, round, home and away team names and score.
fetch saves the live-format replay of a finished match as OUT/<first 8 characters of the match id>/ (manifest.json plus
seg_*.jsonl.gz, each segment checked against the manifest's sha256) and prints the folder. "latest" takes the newest
finished match (of --player-id when given) that has a replay."""
import argparse
import hashlib
import json
import os
import re
import sys
import urllib.error
import urllib.request

API = 'https://api.booster.tech/api/v1/competition'
CDN = 'https://boosterbackend-cdn.booster.tech/'
UA = {'User-Agent': 'booster-tournament-toolkit'}


def _open(url, timeout=60):
    return urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=timeout)


def get(url):
    return json.load(_open(url))['data']


def matches(player_id=None, page=1, page_size=20, finished=True):
    q = f'page={page}&page_size={page_size}' + ('&state=finished' if finished else '')
    if player_id:
        q += f'&player_id={player_id}'
    return get(f'{API}/matches?{q}')['list']


def replay_base(match_id):
    """CDN folder URL of a match's live replay, or None when the match has none."""
    paths = sorted(set(re.findall(r'replays/live/self-hosted/[^"?]+/', json.dumps(get(f'{API}/matches/{match_id}')))))
    return CDN + paths[0] if paths else None


def download(base, out):
    """Manifest and segments from CDN folder base into out. Returns (frames state, missing segment paths)."""
    os.makedirs(out, exist_ok=True)
    man = None
    for name in ('manifest.json', 'final.json'):
        try:
            man = _open(base + name).read()
            break
        except urllib.error.HTTPError:
            continue
    if man is None:
        raise RuntimeError(f'no manifest at {base}')
    open(os.path.join(out, 'manifest.json'), 'wb').write(man)
    m = json.loads(man)
    missing = []
    for s in m['segments']:
        p = os.path.join(out, s['path'])
        if os.path.exists(p) and hashlib.sha256(open(p, 'rb').read()).hexdigest() == s['sha256']:
            continue
        try:
            data = _open(base + s['path']).read()
        except urllib.error.HTTPError:
            missing.append(s['path'])         # the CDN often lacks the final tail segment
            continue
        if hashlib.sha256(data).hexdigest() != s['sha256']:
            raise RuntimeError(f"{s['path']}: sha256 differs from the manifest")
        open(p, 'wb').write(data)
    return m.get('state'), missing


def fetch(match_id, out_root='replays', player_id=None):
    if match_id == 'latest':
        for g in matches(player_id, page_size=20):
            if replay_base(g['id']):
                match_id = g['id']
                break
        else:
            raise RuntimeError('no finished match with a replay on the first page')
    base = replay_base(match_id)
    if not base:
        raise RuntimeError(f'match {match_id} has no live replay')
    out = os.path.join(out_root, match_id[:8])
    state, missing = download(base, out)
    if missing:
        print(f'note: {len(missing)} segment(s) not on the CDN: {" ".join(missing)}', file=sys.stderr)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog='btt replay', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('list', help='finished public matches')
    a.add_argument('--player-id')
    a.add_argument('--page-size', type=int, default=20)
    a.add_argument('--all-states', action='store_true', help='include pending and running matches')
    f = sub.add_parser('fetch', help='download one replay')
    f.add_argument('match_id', help='match id, or latest')
    f.add_argument('--out', default='replays')
    f.add_argument('--player-id')
    o = ap.parse_args(argv)
    if o.cmd == 'list':
        for g in matches(o.player_id, page_size=o.page_size, finished=not o.all_states):
            h, w = g.get('home_team') or {}, g.get('away_team') or {}
            rnd = (g.get('round') or {}).get('index')
            print(g['id'], g.get('state'), f'r{rnd}' if rnd else '-', f"{h.get('name')!r} {g.get('home_score')}-{g.get('away_score')} {w.get('name')!r}")
    else:
        print(fetch(o.match_id, o.out, o.player_id))


if __name__ == '__main__':
    main()
