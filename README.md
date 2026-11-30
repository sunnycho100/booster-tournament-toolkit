# Booster Tournament Toolkit

Research tools for [Booster Champion](https://champion.booster.tech) Season 2, the 3v3 humanoid soccer competition on
the Booster K1 in Booster's official simulator (positions given, no vision). They work for any team's games: read the
public Arena replays, start the official sim from a real moment, run fast 2D matches, and test an agent's decisions on
real frames.

| Tool | Folder and command | What it is for |
|---|---|---|
| **Replay Lens** | [`lens/`](lens/README.md), `btt lens ...` | Read any public Arena game: fetch replays by match id, then detect touches, kick sessions, passes, restarts, goals and shots on target; heatmaps, mp4 clips, text frames |
| **Rewind** | [`rewind/`](rewind/README.md), `btt rewind ...` | Start the official 3D sim from any real replay moment and run N tries with any agent: a closed-loop check of one situation |
| **Pocket Pitch** | [`pitch/`](pitch/README.md), `btt pitch ...` | A calibrated 2D 3v3 sim (walk, kick skill, ball, referee), 10 to 300 times faster than real time depending on the teams; plug in your own team |
| **Agent Grill** | [`grill/`](grill/README.md), `btt grill ...` | Put an agent on the spot: run it open loop on real replay frames for per-robot decision labels, a case suite with expected behaviour, an open-loop grader, a state audit and a rubric reviewer |

## How it fits together

Every tool starts from the same input: a real Arena replay. Replay Lens turns it into events; Agent Grill and Rewind
turn those events into tests at two levels of cost and truth; Pocket Pitch screens many variants in between.

```mermaid
flowchart LR
    API[(Booster public API<br/>and replay CDN)] -->|btt lens fetch| R[Replay folder<br/>manifest + 10 Hz frames]
    R -->|btt lens events| E[Events JSON<br/>touches, kicks, passes,<br/>restarts, goals, shots]
    E -->|btt grill review| F[Rubric flags<br/>with 10 s build-up]
    E -->|btt grill cases| C[Case suite<br/>real moments + CLEAR or PLAY]
    R --> V[Agent views<br/>frame by frame]
    A[Your agent<br/>via an adapter] --> V
    V -->|btt grill labels| L[Decision labels<br/>per robot per frame]
    L --> F
    L -->|btt grill audit| S[State errors]
    C -->|btt grill check| O[Open-loop grades]
    C -->|btt rewind scenes| SC[Scene files]
    E -->|btt rewind scenes| SC
    SC -->|patched official sim<br/>btt rewind run| G[gym.jsonl trials]
    G -->|btt rewind grade, table| CL[Closed-loop outcomes<br/>goals against per scene]
    R -->|btt pitch calibrate| P[Pocket Pitch constants]
    A -->|btt pitch run| M[Full 2D matches<br/>goal difference]
    P --> M
```

**Replay Lens** reads the Arena live format (a manifest with the referee's event log, and gzipped JSON frames at 10 Hz
with every robot's pose, upDot and active kick command). The referee's clock runs about 1 to 2 s ahead of the frames, so
it first fits that lag from where the touching robots stand. The referee only logs a touch when the touching side
changes, so teammate touches come from the ball itself: a velocity jump with a robot in reach, matched to that robot's
kick command. Every kick session then gets contact, intent (shot, pass, clearance, other, from the aim at contact) and
an outcome from what touched the ball next.

**Agent Grill** builds, for every frame, exactly what a team's agent would receive: own frame (attacking +x), game
state 0.2 s late as the game controller sends it, penalties, fallen robots. An adapter feeds it to your agent and
records what each robot decides and which kick it commands, without executing anything. The rubric reviewer runs
fifteen detectors over the events and labels (slow clears, loose balls near the box, lost restarts, keeper off the
shot line, decision flips) and links each flag to a goal or near goal within 10 s. The case suite cuts real dangerous
moments with the behaviour expected there, and the grader scores agents on the robot whose decision counts.

**Rewind** is the closed-loop check. A six-line hook in the official sim's game controller hands each world frame to
the injector, which stops play, places the ball and all six robots where they were in the replay, releases them, and
logs 0.1 s frames until a goal, the ball going out, or a time limit. The same scene runs N times per agent, so the
result is a rate (goals against, our first touch, ball out) instead of one outcome.

**Pocket Pitch** is a 30 Hz 2D model of the same game: walk and turn limits, the kick skill's approach and settle
timing, launch speed and spray by power, roll, bounce, blocks, keepers, falls and the S2 referee. Constants are fitted
on real games (`btt pitch calibrate` re-measures them), and agents plug in through the same robot backend interface
they use in the real runtime, so a starter-framework agent runs unchanged.

## The correction loop

The tools were built for one loop, run after every game before an agent change ships:

```mermaid
flowchart TD
    A[Official game played] --> B[btt lens fetch + events]
    B --> C[btt grill review + audit<br/>our own mistakes first]
    C --> D[Name the code path that ran<br/>and a generic rule that fixes it]
    D --> E[Change the agent]
    E --> F[btt grill check<br/>open loop on the case suite]
    F -->|rule misfires| D
    F --> G[btt pitch run<br/>many fast 2D matches]
    G -->|goal difference drops| D
    G --> H[btt rewind<br/>closed-loop A/B on the same moments]
    H -->|worse| D
    H -->|bad behaviour gone,<br/>nothing new| I[Ship]
    I --> A
```

- **Mistakes before opponents.** The review leads with what our own agent did wrong, and each fix is a generic rule
  that the real positions would have chosen, not a patch tuned to one moment or one opponent.
- **Open loop proposes, closed loop decides.** Agent Grill is cheap and runs on every case, but it only checks the
  decision, not what follows. A change ships when the closed-loop A/B removes the bad behaviour without adding another.
- **Defensive changes need the most evidence.** A switch that makes a robot hold instead of playing the ball can look
  right on every replay frame and still lose games; give it a closed-loop A/B over 30 or more trials per scene before
  it plays an official game.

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
