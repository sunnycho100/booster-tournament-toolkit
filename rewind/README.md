# Rewind

Start the official 3D sim from any real replay moment and play it out again, as many times as you like.

Takes a moment from a real Arena replay (a goal against, any game-clock time, or a behaviour case), places the ball and
all six robots where they were, and lets the agents play it out in Booster's official 3D simulator, N times per scene.
This is the closed-loop check: it shows what the agent's decision leads to, not only what it decides.

Nothing of Booster's simulator or framework ships here. `btt rewind setup` reads `service.py` from your own sim
image, adds a six-line hook, and writes the patched copy plus `gym.py` (this toolkit's injector) for you to mount.

## How it works

`gym.py` runs inside the sim's game controller. With a scene file mounted it replaces the referee rules for the
whole match: for each trial it stops play, picks up the robots listed as off, places ball and robots (`settle` seconds,
twice, so the physics settles), restarts play with the scene's set play and kicking side, and logs ball, robot poses,
upDot and ball contacts every 0.1 s to `gym.jsonl` in the sim's result directory. A trial ends at a goal, 1 s after
the ball leaves the pitch, or after `dur` seconds. After the last trial it writes `gym_done`.

## Setup guide (your own install)

1. Have a working headless match on your machine: the sim container plus two team containers, as Booster's
   instructions describe. Note the sim image name and how your script starts the sim container.
2. Patch:

   ```bash
   btt rewind setup --image YOUR_SIM_IMAGE --out patch
   ```

   (`--service-file service.py` patches a copy you extracted instead; `--gc-dir` if the game_control folder is
   elsewhere in your image; `--sudo` if docker needs it.) It prints three volume flags.
3. Add those flags to the sim container's `docker run` in your match script, with the scene file as the third mount:

   ```
   -v "PATCH/service.py:/usr/local/booster_robot/booster_robocup_sim/extensions/game_control/service.py:ro"
   -v "PATCH/gym.py:/usr/local/booster_robot/booster_robocup_sim/extensions/game_control/gym.py:ro"
   -v "SCENE.json:/gym/scene.json:ro"
   ```

   Run the match long enough for every trial (a chunk of 40 trials at 2.5 s settle and 15 s each needs about
   12 minutes of sim time, so set the match length and any hang timeouts above that), and stop it when
   `RESULT_DIR/gym_done` appears.
4. Make your script take the scene file and a run name as arguments, e.g. `bash my_match.sh SCENE.json NAME`, and keep
   the sim's result directory per run name.

Without a scene file mounted the patched sim behaves exactly as before.

## Commands

| Command | Does |
|---|---|
| `btt rewind setup (--image IMG \| --service-file F) --out DIR` | patched `service.py` and `gym.py` in DIR, mount flags printed |
| `btt rewind scenes OUT REPLAY --team TEAM (--goals-against \| --at CLOCKS)` or `OUT --cases CASES.json` | `OUT/scenes.json` and `OUT/chunk_NN.json` |
| `btt rewind run CHUNK_DIR --cmd 'CMD {scene} {name}' [--parallel 1] [--dry-run]` | runs each chunk through your command, renames it `done_NN.json`, logs to `run.log` |
| `btt rewind grade RESULT [...]` | one JSON line per trial; RESULT is a gym.jsonl, a folder holding them, or a .tar.gz archive |
| `btt rewind table rows.jsonl [--json]` | goal-against, goal-for, out, first-touch and fall rates per scene and variant |

`scenes` flags: `--variants real,move:P:DX:DY,goalside:P,grid` (start positions moved from the real ones, to test
what a different spot would have changed), `--reps 8`, `--per-chunk 40`, `--settle 2.5`, `--dur 15`, `--lead LO-HI`.
The team under test becomes sim team 1 (robot1 to robot3, its goal at x -7), so put the agent under test on team 1
in your match command.

## Worked example

```bash
GAME=$(btt lens fetch latest --out replays)
btt rewind scenes scenes $GAME --team away --goals-against --variants real,goalside:1 --reps 4
```

prints each scene (`<game>_g367 lead 7.9 s, ball 0.0 m/s at the start, noSetPlay, off []`) and writes the chunks.
With your sim set up:

```bash
btt rewind run scenes --cmd 'bash my_match.sh {scene} {name}' --parallel 2
btt rewind grade results > rows.jsonl
btt rewind table rows.jsonl
```

The table gives, per scene and variant, how often the replayed situation still ends in a goal against.

## Known limits

- Ball and robot velocities cannot be set (the sim has no command for it), so every scene starts at the nearest
  still-ball moment before the event, and robots start standing. A scene chosen 4 to 12 s before a goal reproduces
  the positions, not the momentum.
- The referee rules are off during trials: no penalties, no restarts. A trial measures play, not rule compliance.
- Agents keep their in-match memory across trials of one chunk; trials are shuffled per rep so this drift hits every
  variant alike.
- The patch anchors on one line of the sim's `service.py`; another sim version may need a new anchor, and
  `setup` says so instead of patching.
- Tested against the S2 sim of November 2026. The toolkit's own tests run `gym.py` against a stub game controller,
  not the real sim.
