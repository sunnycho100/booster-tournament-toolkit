# Booster Tournament Toolkit

Research tools for [Booster Champion](https://champion.booster.tech) Season 2, the 3v3 humanoid soccer competition on
the Booster K1 in Booster's official simulator (positions given, no vision). They grew out of a university research
project and work for any team's games: read the public Arena replays, start the official sim from a real moment, run
fast 2D matches, and test an agent's decisions on real frames.

| Folder | Command | What it is for |
|---|---|---|
| [`replay/`](replay/README.md) | `btt replay ...` | Fetch public replays by match id, then detect touches, kick sessions, passes, restarts, goals and shots on target; heatmaps, mp4 clips, text frames |
| [`injector/`](injector/README.md) | `btt injector ...` | Start the official 3D sim from any real replay moment and run N tries with any agent: a closed-loop check of one situation |
| [`surrogate/`](surrogate/README.md) | `btt surrogate ...` | A 2D 3v3 sim with the calibrated walk, kick skill, ball and referee, 10 to 300 times faster than real time depending on the teams; plug in your own team |
| [`behaviour/`](behaviour/README.md) | `btt behaviour ...` | Run an agent open loop on real replay frames: per-robot decision labels, a case suite with expected behaviour, an open-loop grader, a state audit and a rubric reviewer |

AI coding agents: read [AGENTS.md](AGENTS.md) (also packaged as a Claude Code skill in
[`skills/booster-toolkit/`](skills/booster-toolkit/SKILL.md)).

## Install

Python 3.10 or newer. The only dependencies are numpy and matplotlib; `btt replay clip` also needs ffmpeg.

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
match id from `btt replay list` works the same way); no replay data ships with the toolkit.

### Replay

```bash
btt replay list --page-size 5
```

```bash
GAME=$(btt replay fetch latest --out replays) && echo $GAME
```

```bash
btt replay events $GAME --us home --out review
```

```bash
btt replay heatmap review/heat_away away $GAME
```

```bash
btt replay frames $GAME 60-70
```

`review/<game>.md` is the readable report; `review/<game>.json` holds every measured row.

### Injector (needs your own Booster sim install)

```bash
btt injector scenes scenes $GAME --team home --goals-against --reps 4
```

```bash
btt injector setup --image YOUR_SIM_IMAGE --out patch
```

```bash
btt injector run scenes --cmd 'bash my_match.sh {scene} {name}'
```

```bash
btt injector grade results > rows.jsonl && btt injector table rows.jsonl
```

The first command works anywhere. The last three need the official sim; see [injector/README.md](injector/README.md)
for the setup guide and what `my_match.sh` must do.

### Surrogate

```bash
btt surrogate run example passive --matches 2 --minutes 3
```

```bash
btt surrogate calibrate $GAME
```

Plug in your own team with `MODULE:CLASS`, or a starter-framework agent with `framework:PATH`.

### Behaviour

```bash
btt behaviour labels example $GAME home labels.json
```

```bash
btt behaviour review $GAME --us home --labels labels.json --out rubric
```

```bash
btt behaviour cases cases.json $GAME --us home
```

```bash
btt behaviour check cases.json check EXAMPLE=example
```

```bash
btt behaviour audit $GAME --us home labels.json audit.md
```

Replace `example` with `framework:PATH_TO_YOUR_AGENT` (or your own adapter class) to test your agent.

## A finding worth knowing first

Open-loop checks on real frames are fast and catch many decision errors, but they can reward behaviour that loses in
play. In one of our goal-kick changes the open-loop pass rate on the case suite went up while closed-loop goals
against from the same moments (injector trials) rose from 3% to 36%. Use `btt behaviour check` to find candidates and
`btt injector` trials to decide. Details in [behaviour/README.md](behaviour/README.md).

## What is not here

The authors' competition agent, its strategies and parameters are not part of this toolkit, and no replay data,
opponent analyses or Booster software are included. The injector ships only its own patch logic and applies it to
your copy of the sim. See [NOTICE](NOTICE).

## License

MIT, see [LICENSE](LICENSE).
