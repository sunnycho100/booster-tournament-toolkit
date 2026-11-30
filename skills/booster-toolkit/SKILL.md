---
name: booster-toolkit
description: Use the Booster Tournament Toolkit (btt CLI) to fetch Booster Champion S2 Arena replays, detect game events, review a team's mistakes, test an agent open loop on real frames, run 2D surrogate matches, and replay real moments in the official sim. Use when the task involves Booster Champion replays, 3v3 humanoid soccer analysis, or testing a Booster agent.
---

# Booster Tournament Toolkit skill

Everything is one CLI, `btt`, installed with `pip install -e .` (Python 3.10+, numpy, matplotlib; ffmpeg only for
clips). Every command prints a short summary line and writes files; read the files, not the console, for results.
`btt COMPONENT COMMAND -h` gives the flags. All commands are CPU only.

## Ground rules

- Run `btt selfcheck` first; it must end with `selfcheck ok: replay, injector, surrogate, behaviour`.
- Fetch data, never invent it: `btt replay list` and `btt replay fetch MATCH_ID|latest --out replays`. The folder name
  printed by `fetch` is the REPLAY argument of every other command.
- TEAM arguments (`--us`, `--team`, SIDE) accept `home`, `away`, a team name or an externalTeamId.
- Game-clock times are seconds from kickoff (0 to 600). Positions in review, cases and scenes are in the measured
  team's frame: its own goal at x -7, the field 14 by 9 m.
- Heavy work (many surrogate matches, injector trials) belongs on a machine with spare cores; `--procs` and
  `--parallel` default to 1.
- Open-loop results (`btt behaviour check`) suggest; closed-loop trials (`btt injector`) decide. Do not report an
  open-loop gain as an improvement in play.

## Tasks and where the answer is

| Task | Command | Read |
|---|---|---|
| What happened in a game | `btt replay events REPLAY --us TEAM --out DIR --no-png` | `DIR/<game>.json`: `goals`, `kicks`, `passes`, `restarts`, `conflicts`, `clears`, `keeper_shots`, `support`, `flags`; `DIR/<game>.md` for people |
| Kick outcomes of one team | same | `kicks` rows with `who == "us"`: `contact`, `intent`, `outcome`, `power`, `aim`, `speed`, `zone` |
| How a team takes restarts | `btt replay events` per game, then `btt replay restarts OUT.md T=DIR/*.json` | `OUT.md` table |
| Where a team defends | `btt replay heatmap OUT TEAM REPLAY...` | printed ball-side shares, `OUT.png` |
| Look at a moment | `btt replay frames REPLAY 60-75` (text) or `btt replay clip out.mp4 --replay R --us home --start 60 --end 75` | stdout, mp4 |
| Mistakes of a team | `btt behaviour review REPLAY --us TEAM --out DIR [--adapter A]` | `DIR/<game>.json` `flags`: `cat`, `clock`, `what`, `better`, `led_to` (goal, near or null), `score` (severity) |
| An agent's decisions on real frames | `btt behaviour labels ADAPTER REPLAY SIDE OUT.json` | rows `[clock, {player number: label}]`; `{"err": Name}` rows are exceptions |
| Compare agents on real moments | `btt behaviour cases CASES.json REPLAY... --us TEAM`, then `btt behaviour check CASES.json P A=SPEC B=SPEC` | `P.md` pass counts; `P.json` per case: `lead_s`, `goalward`, `play_ok`, `flicker` |
| State errors of an agent | `btt behaviour audit REPLAY --us TEAM LABELS.json OUT.md` | `OUT.md` sections flicker, unfocused, drifting, lone_chase, rolling |
| Many fast matches | `btt surrogate run A B --matches N` | JSON line per match (`score` from A's side), last line the mean goal difference and se |
| Check the surrogate's physics on new games | `btt surrogate calibrate REPLAY...` | measured against model per constant |
| Replay a real moment in the official sim | `btt injector scenes OUT REPLAY --team T --goals-against` (or `--at`, `--cases`), then the user's match command via `btt injector run`, then `btt injector grade` and `btt injector table` | table rows: `goal_against`, `ours_first`, `out`, `fell` percent per scene and variant |

Adapter and team specs: `example`, `framework:DIR` (Booster starter-framework agent), `MODULE:CLASS` (user code);
surrogate teams also `passive` and `official` (needs the user's Booster Studio install, `BTT_OFFICIAL_AGENT`).

## Reading results

- `kicks[].outcome` values: `teammate`, `opponent`, `goal`, `goal against`, `loose`, `out, <restart> won|lost`, and
  for kicks without contact `no contact, opponent first|teammate first|never reached ball|reached ball, no kick`.
- `restarts[].option` (kickoffs of the measured team): `W` wide pass, `T` two-robot tap, `C` carry.
- Review `led_to = "goal"` means a goal against came within 10 s after the flag; goals against list their build-up.
- A case `passed` (check.py): CLEAR needs `lead_s >= 0` and not `goalward`; PLAY needs `play_ok`.
- Injector `goal` is only counted while the ball is in play; the first time the ball leaves, the trial's outcome is
  fixed.

## Limits to state when reporting

- The injector cannot set velocities: scenes start at the nearest still-ball moment, robots standing.
- The surrogate does not rank kick-timing changes and over-converts long shots (surrogate/CALIBRATION.md).
- Open-loop labels assume the world went on as it really did.
- Contact and touches are inferred from 10 Hz frames.

## Repository layout

`btt/` CLI and selfcheck; `replay/`, `injector/`, `surrogate/`, `behaviour/` one component each (installed as
`btt.replay`, `btt.injector`, `btt.surrogate`, `btt.behaviour`), each with a README and `tests/test_<component>.py`.
Run one component's tests with `btt selfcheck replay`.

This skill mirrors AGENTS.md at the repository root. Install the toolkit first: `pip install -e .` in the repository.
