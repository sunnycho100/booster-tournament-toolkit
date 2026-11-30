---
name: booster-toolkit
description: Use the Booster Tournament Toolkit (btt CLI: Replay Lens, Rewind, Pocket Pitch, Agent Grill) to fetch Booster Champion S2 Arena replays, detect game events, review a team's mistakes, grill an agent open loop on real frames, run 2D surrogate matches, and replay real moments in the official sim. Use when the task involves Booster Champion replays, 3v3 humanoid soccer analysis, or testing a Booster agent.
---

# Booster Tournament Toolkit skill

Everything is one CLI, `btt`, installed with `pip install -e .` (Python 3.10+, numpy, matplotlib; ffmpeg only for
clips). Every command prints a short summary line and writes files; read the files, not the console, for results.
`btt COMPONENT COMMAND -h` gives the flags. All commands are CPU only.

## Ground rules

- Run `btt selfcheck` first; it must end with `selfcheck ok: lens, rewind, pitch, grill`.
- Fetch data, never invent it: `btt lens list` and `btt lens fetch MATCH_ID|latest --out replays`. The folder name
  printed by `fetch` is the REPLAY argument of every other command.
- TEAM arguments (`--us`, `--team`, SIDE) accept `home`, `away`, a team name or an externalTeamId.
- Game-clock times are seconds from kickoff (0 to 600). Positions in review, cases and scenes are in the measured
  team's frame: its own goal at x -7, the field 14 by 9 m.
- Heavy work (many Pocket Pitch matches, Rewind trials) belongs on a machine with spare cores; `--procs` and
  `--parallel` default to 1.
- Open-loop results (`btt grill check`) suggest; closed-loop trials (`btt rewind`) decide. Do not report an
  open-loop gain as an improvement in play.

## Tasks and where the answer is

| Task | Command | Read |
|---|---|---|
| What happened in a game | `btt lens events REPLAY --us TEAM --out DIR --no-png` | `DIR/<game>.json`: `goals`, `kicks`, `passes`, `restarts`, `conflicts`, `clears`, `keeper_shots`, `support`, `flags`; `DIR/<game>.md` for people |
| Kick outcomes of one team | same | `kicks` rows with `who == "us"`: `contact`, `intent`, `outcome`, `power`, `aim`, `speed`, `zone` |
| How a team takes restarts | `btt lens events` per game, then `btt lens restarts OUT.md T=DIR/*.json` | `OUT.md` table |
| Where a team defends | `btt lens heatmap OUT TEAM REPLAY...` | printed ball-side shares, `OUT.png` |
| Look at a moment | `btt lens frames REPLAY 60-75` (text) or `btt lens clip out.mp4 --replay R --us home --start 60 --end 75` | stdout, mp4 |
| Mistakes of a team | `btt grill review REPLAY --us TEAM --out DIR [--adapter A]` | `DIR/<game>.json` `flags`: `cat`, `clock`, `what`, `better`, `led_to` (goal, near or null), `score` (severity) |
| An agent's decisions on real frames | `btt grill labels ADAPTER REPLAY SIDE OUT.json` | rows `[clock, {player number: label}]`; `{"err": Name}` rows are exceptions |
| Compare agents on real moments | `btt grill cases CASES.json REPLAY... --us TEAM`, then `btt grill check CASES.json P A=SPEC B=SPEC` | `P.md` pass counts; `P.json` per case: `lead_s`, `goalward`, `play_ok`, `flicker` |
| State errors of an agent | `btt grill audit REPLAY --us TEAM LABELS.json OUT.md` | `OUT.md` sections flicker, unfocused, drifting, lone_chase, rolling |
| Many fast matches | `btt pitch run A B --matches N` | JSON line per match (`score` from A's side), last line the mean goal difference and se |
| Check Pocket Pitch's physics on new games | `btt pitch calibrate REPLAY...` | measured against model per constant |
| Replay a real moment in the official sim | `btt rewind scenes OUT REPLAY --team T --goals-against` (or `--at`, `--cases`), then the user's match command via `btt rewind run`, then `btt rewind grade` and `btt rewind table` | table rows: `goal_against`, `ours_first`, `out`, `fell` percent per scene and variant |

Adapter and team specs: `example`, `framework:DIR` (Booster starter-framework agent), `MODULE:CLASS` (user code);
Pocket Pitch teams also `passive` and `official` (needs the user's Booster Studio install, `BTT_OFFICIAL_AGENT`).

## Reading results

- `kicks[].outcome` values: `teammate`, `opponent`, `goal`, `goal against`, `loose`, `out, <restart> won|lost`, and
  for kicks without contact `no contact, opponent first|teammate first|never reached ball|reached ball, no kick`.
- `restarts[].option` (kickoffs of the measured team): `W` wide pass, `T` two-robot tap, `C` carry.
- Review `led_to = "goal"` means a goal against came within 10 s after the flag; goals against list their build-up.
- A case `passed` (check.py): CLEAR needs `lead_s >= 0` and not `goalward`; PLAY needs `play_ok`.
- Injector `goal` is only counted while the ball is in play; the first time the ball leaves, the trial's outcome is
  fixed.

## Limits to state when reporting

- Rewind cannot set velocities: scenes start at the nearest still-ball moment, robots standing.
- Pocket Pitch does not rank kick-timing changes and over-converts long shots (pitch/CALIBRATION.md).
- Open-loop labels assume the world went on as it really did.
- Contact and touches are inferred from 10 Hz frames.

## Repository layout

`btt/` CLI and selfcheck; one folder per tool: `lens/` Replay Lens, `rewind/` Rewind, `pitch/` Pocket Pitch, `grill/` Agent Grill (installed as
`btt.lens`, `btt.rewind`, `btt.pitch`, `btt.grill`), each with a README and `tests/test_<component>.py`.
Run one component's tests with `btt selfcheck lens`.

This skill mirrors AGENTS.md at the repository root. Install the toolkit first: `pip install -e .` in the repository.
