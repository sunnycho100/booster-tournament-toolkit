# Booster Tournament Toolkit

Research tools for [Booster Champion](https://champion.booster.tech) Season 2, the 3v3 humanoid soccer competition on
the Booster K1 in Booster's official simulator (positions given, no vision). They grew out of a university research
project and work for any team's games: read the public Arena replays, start the official sim from a real moment, run
fast 2D matches, and test an agent's decisions on real frames.

| Tool | Folder and command | What it is for |
|---|---|---|
| **Replay Lens** | [`lens/`](lens/README.md), `btt lens ...` | Read any public Arena game: fetch replays by match id, then detect touches, kick sessions, passes, restarts, goals and shots on target; heatmaps, mp4 clips, text frames |
| **Rewind** | [`rewind/`](rewind/README.md), `btt rewind ...` | Start the official 3D sim from any real replay moment and run N tries with any agent: a closed-loop check of one situation |
| **Pocket Pitch** | [`pitch/`](pitch/README.md), `btt pitch ...` | A calibrated 2D 3v3 sim (walk, kick skill, ball, referee), 10 to 300 times faster than real time depending on the teams; plug in your own team |
| **Agent Grill** | [`grill/`](grill/README.md), `btt grill ...` | Put an agent on the spot: run it open loop on real replay frames for per-robot decision labels, a case suite with expected behaviour, an open-loop grader, a state audit and a rubric reviewer |

AI coding agents: read [AGENTS.md](AGENTS.md) (also packaged as a Claude Code skill in
[`skills/booster-toolkit/`](skills/booster-toolkit/SKILL.md)).

## Install

Python 3.10 or newer. The only dependencies are numpy and matplotlib; `btt lens clip` also needs ffmpeg.

```bash
git clone https://github.com/sunnycho100/booster-tournament-toolkit.git
```

```bash
cd booster-tournament-toolkit && python3 -m venv .venv && . .venv/bin/activate && pip install -e .
```

```bash
btt selfcheck
```

`btt selfcheck` runs every component's unit tests on a small scripted replay (no network, a few seconds of CPU).
`btt -h` lists every command; `btt COMPONENT COMMAND -h` shows a command's flags.

## Quickstart

Each block runs end to end from the repo folder. The first one fetches the newest finished public Arena match (any
match id from `btt lens list` works the same way); no replay data ships with the toolkit.

### Replay Lens

```bash
btt lens list --page-size 5
```

```bash
GAME=$(btt lens fetch latest --out replays) && echo $GAME
```

```bash
btt lens events $GAME --us home --out review
```

```bash
btt lens heatmap review/heat_away away $GAME
```

```bash
btt lens frames $GAME 60-70
```

`review/<game>.md` is the readable report; `review/<game>.json` holds every measured row.

### Rewind (needs your own Booster sim install)

```bash
btt rewind scenes scenes $GAME --team home --goals-against --reps 4
```

```bash
btt rewind setup --image YOUR_SIM_IMAGE --out patch
```

```bash
btt rewind run scenes --cmd 'bash my_match.sh {scene} {name}'
```

```bash
btt rewind grade results > rows.jsonl && btt rewind table rows.jsonl
```

The first command works anywhere. The last three need the official sim; see [rewind/README.md](rewind/README.md)
for the setup guide and what `my_match.sh` must do.

### Pocket Pitch

```bash
btt pitch run example passive --matches 2 --minutes 3
```

```bash
btt pitch calibrate $GAME
```

Plug in your own team with `MODULE:CLASS`, or a starter-framework agent with `framework:PATH`.

### Agent Grill

```bash
btt grill labels example $GAME home labels.json
```

```bash
btt grill review $GAME --us home --labels labels.json --out rubric
```

```bash
btt grill cases cases.json $GAME --us home
```

```bash
btt grill check cases.json check EXAMPLE=example
```

```bash
btt grill audit $GAME --us home labels.json audit.md
```

Replace `example` with `framework:PATH_TO_YOUR_AGENT` (or your own adapter class) to test your agent.

## A finding worth knowing first

Open-loop checks on real frames are fast and catch many decision errors, but they can reward behaviour that loses in
play. In one of our goal-kick changes the open-loop pass rate on the case suite went up while closed-loop goals
against from the same moments (Rewind trials) rose from 3% to 36%. Use `btt grill check` to find candidates and
`btt rewind` trials (Rewind) to decide. Details in [grill/README.md](grill/README.md).

## What is not here

The authors' competition agent, its strategies and parameters are not part of this toolkit, and no replay data,
opponent analyses or Booster software are included. Rewind ships only its own patch logic and applies it to
your copy of the sim. See [NOTICE](NOTICE).

## License

MIT, see [LICENSE](LICENSE).
