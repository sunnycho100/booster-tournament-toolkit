# Pocket Pitch

A fast, calibrated 2D 3v3 sim for screening many variants before spending real sim time.

Point robots with the calibrated walk and kick skill, a ball with height, bounce and roll, robot and goal-frame
contact, and the S2 referee (kickoffs, throw-ins, goal kicks, corners, indirect restarts, motion, idle, fallen and
positioning penalties). Each team sees its own frame, like the real ground-truth topics. One 10-minute match takes a
few seconds to a minute of one CPU depending on the teams, so it is for screening many variants before spending real
sim time. Constants and how they were fitted: [CALIBRATION.md](CALIBRATION.md).

## Teams

A team is any class with `bind(sim, team, backends)` and `act(sim)` (called every 1/30 s) and an `errors` count.
Each backend drives one robot like the real one: `set_velocity(vx, vy, vyaw)` (body frame), `kick(direction, power,
ball_x, ball_y)` (direction relative to the body, power 1 to 10; it starts or steers the kick skill), `release_kick()`,
`request_mode("walk")`, `get_up()`, and the `mode` and `fall_down_state` properties. Read the world with
`teams.team_view(sim, team)` and the game state from `sim.state`, `sim.set_play`, `sim.kicking`, `sim.stopped` or
`sim.game_dict()`. [example_agent.py](example_agent.py) is a short template.

Team specs on the command line:

| Spec | Team |
|---|---|
| `example` | the example team |
| `passive` | never moves |
| `official` | Booster's official AI from your Booster Studio install (`BTT_OFFICIAL_AGENT` = path of its `com.booster.default3v3ai.agent`; needs `pip install py_trees`) |
| `framework:DIR[:K=V,...]` | an agent on Booster's starter framework (`DIR/src/main.py`), run unchanged; `K=V` overrides its `param` module |
| `MODULE:CLASS` | your own class |

## Commands

```
btt pitch run A B [--matches 2] [--minutes 10] [--seed 0] [--param KEY=VALUE ...] [--procs 1] [--events]
btt pitch calibrate REPLAY [REPLAY ...] [--json OUT.json]
```

`run` plays A against B, alternating ends, and prints one JSON line per match (score from A's side, shots on target,
strikes, penalties by rule, restarts, falls, live share, wall time) and the mean goal difference with its standard
error. `--param` changes a constant of `params.py` for every match. `--events` prints goals, restarts and penalties
(team numbers are the sim's: 1 home, 2 away).

`calibrate` measures walk speeds, turn rate, acceleration, the roll deceleration and kick speeds by power on real
replays and prints them next to the model's constants.

From Python:

```python
from btt.pitch.sim import Sim
from btt.pitch.teams import make_team
res = Sim(make_team("example"), make_team("official"), seed=1, minutes=5, params={"KICK_COMMIT": 0}).run()
print(res["score"], res["penalties"])
```

## Worked example

```bash
btt pitch run example passive --matches 4 --minutes 3
```

```bash
btt pitch run framework:path/to/your-agent official --matches 20 --procs 4
```

```bash
GAME=$(btt lens fetch latest --out replays) && btt pitch calibrate $GAME
```

## Known limits

Read the agreement table in [CALIBRATION.md](CALIBRATION.md) before trusting a result. In short: full-match goal
difference against the official AI and goal-kick clears rank changes the way the real sim does; changes to kick
timing do not rank reliably (the surrogate has no kick-command flap and close lined-up kicks run about 0.6 s slow);
long-range shots score more than in 3D; restart kicks spray when the taker starts turned (set `KICK_TURN_DEG=181` for
restart-only episodes). Robots are points with a contact radius: no falls from collisions beyond a fitted rate, no
arms, no vision.
