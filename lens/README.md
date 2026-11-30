# Replay Lens

Read any public Arena game: fetch replays and turn them into touches, kicks, passes, restarts, goals and shots.

Reads the live-format replays that Booster Champion's Arena publishes for every finished match, and turns one game
into tables of events.

## Data source

- Match list and match detail: the public competition API at `https://api.booster.tech/api/v1/competition`
  (`/matches?page=1&page_size=20&state=finished[&player_id=ID]`, `/matches/MATCH_ID`). No sign-in.
- Replay files: `https://boosterbackend-cdn.booster.tech/replays/live/self-hosted/MATCH_ID/attempt-N/UUID/`, a
  `manifest.json` (teams, score, the referee's event log, the list of segments with sha256) and `seg_NNNNNN.jsonl.gz`
  frame segments at 10 Hz (ball position, every robot's base position, quaternion and upDot, and each robot's active
  kick command in `commandIntents`).
- The referee's event `simTime` runs ahead of frame time by a per-match lag (about 1.0 to 1.9 s). Every tool fits it
  from where the touching robots stand (`io.lagfit`).

## Commands

| Command | Input | Output |
|---|---|---|
| `btt lens list [--player-id ID] [--page-size 20] [--all-states]` | the API | one line per match: id, state, round, teams and score |
| `btt lens fetch MATCH_ID\|latest [--out replays] [--player-id ID]` | a match id | `OUT/<first 8 characters of the id>/`, its path printed |
| `btt lens events REPLAY --us TEAM --out DIR [--no-png]` | a replay folder | `DIR/<game>.md`, `DIR/<game>.json`, `DIR/<game>_png/` |
| `btt lens heatmap OUT_PREFIX TEAM REPLAY [REPLAY ...]` | replays | `OUT_PREFIX.png`, ball-side shares printed |
| `btt lens clip OUT.mp4 SPEC.json` or `--replay R --us home --start S --end E` | a replay and clock windows | an mp4 with caption cards |
| `btt lens frames REPLAY START-END [...]` | a replay | positions once a second as text |
| `btt lens restarts OUT.md LABEL=GLOB [...]` | `events` JSON files | a restart-style table |
| `btt lens synth OUT_DIR` | nothing | a 26 s scripted demo replay (used by the self-checks) |

TEAM is `home`, `away`, a team name or an externalTeamId as the manifest has it. Clock times are game-clock seconds
(0 to 600).

## What `events` measures

For the team given by `--us` ("us") and its opponent ("them"):

- **touches**: the referee logs a touch only when the touching side changes, so passes and teammate touches come from
  the ball itself (a velocity jump with a robot in reach), matched to that robot's kick command when it has one.
- **kicks**: every kick command session of both teams with contact or not, time from the command to contact, intent
  (shot when the aim is inside the goal mouth within 20 degrees and power is 4 or more, pass when aimed within 20
  degrees of a teammate 0.8 to 12 m away, clearance from the own third, other) and outcome (teammate, opponent, goal,
  out and who won it, loose; for no contact: opponent first, never reached the ball, reached it but did not kick).
- **passes**: receiver, time to receive, intercepted, the lane blocked by an opponent within 0.6 m of the line.
- **restarts**: kickoffs (option W wide pass 45 degrees or more off forward, T two-robot tap, C carry), throw-ins,
  goal kicks and corners: taker, delay, power, aim, next touch, what happened within 5 and 10 s.
- **goals** with the last four touches, the scoring kick and every position 10 s before; **shots on target** with the
  keeper's distance from the shot line at the strike and when the ball reached it.
- **ownership conflicts** (two of ours within 1 m of the ball), **clears** in our third (time on the ball, turn), and
  **support depth** (where the off-ball field robot is while we attack).
- **flags**: goals, lost restarts, blocked or intercepted passes, long conflicts, slow clears and missed shot lines,
  each with a PNG of the moment.

## Worked example

```bash
GAME=$(btt lens fetch latest --out replays)
btt lens events $GAME --us home --out review
```

prints a one-line summary such as `abcd1234: 4 goals, 88 kicks, 12 passes, 44 restarts, 14 conflicts, 31 flags -> review`.
Read the restarts of one side from the JSON:

```bash
python3 -c "import json,sys; R=json.load(open(sys.argv[1])); [print(r['clock'], r['kind'], r['who'], r.get('taker'), r.get('out10')) for r in R['restarts']]" review/*.json
```

Clip the first goal with 10 s of build-up (needs ffmpeg):

```bash
btt lens clip goal.mp4 --replay $GAME --us home --start 80 --end 96 --title "first goal"
```

## Known limits

- Home is taken to attack +x in `events` (true in every Arena replay we checked); `heatmap` and the behaviour tools
  read the side from `commandIntents`.
- The CDN sometimes lacks the final segment of a match. `fetch` saves the rest and says which segment is missing; the
  referee log still has the final score and all events.
- Contact and intent are inferred from 10 Hz frames: two kicks less than 0.2 s apart can merge, and a touch by a robot
  without a kick command goes to the nearest robot in reach.
- Lag fitting needs referee touch events; a replay with almost no play gives a rough lag.
