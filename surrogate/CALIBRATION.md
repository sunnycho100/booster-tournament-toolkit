# Surrogate calibration

Every constant in `params.py` carries a comment with the measurement it came from. Sources: Season 1 replays (S1),
Season 2 Arena replays and headless matches in the official sim (S2), scripted single-robot drills in the official sim,
and per-frame decision logs of agents matched to their replays. `btt surrogate calibrate` measures the main ones on
any replays you fetch.

## What was fitted, and on what

| Part | Constants | Fitted on |
|---|---|---|
| Walk | `WALK_FWD 1.19`, `WALK_BACK 0.40`, `WALK_LAT 0.53` m/s, `TURN_MAX 2.3` rad/s, `WALK_TAU`, `WALK_ACC` | S1 robot tracks, 0.4 s differences (p99 and p1); the command-to-speed gains (`WALK_GAIN 1.33`, `TURN_GAIN 1.8`) on the official AI in S2 |
| Kick skill timing | `SKILL_START_S`, `SKILL_SPEED`, settle and align terms | S1 agent logs: start to contact T = 1.21 + 0.81 d + 0.52 phi (d = distance, phi = turn to the kick line) |
| Kick result | `KICK_TABLE` (launch speed, bias and spread by power), `HARD_*`, `LOFT_Q` | S2 drills plus 179 in-game contacts; 672 power-6+ match kicks for the two hard-kick modes; 2,505 launches for loft |
| Contest | `CONTEST_BANDS`, `KICK_SD_ROLLING`, `KICK_ROLLING_RANDOM_V` | 654 S2 contacts by the nearest opponent's distance; rolling-ball contacts |
| Ball | `ROLL_A 0.39`, `ROLL_B 0.14` (dv/dt = -(a + b v)), bounce | 66 S2 free rolls, error 0.28 m |
| Blocks and keepers | `BLOCK_*`, `SLOW_*`, `MED_*`, `KEEPER_*` | goal rates of real shots replayed through the block model: 41.6% against 41.7% (S1 shots on frame), 13.1% against 13.4% (S2 slow balls), 29.9% against 30.4% (S2 medium balls) |
| Falls | `FALL_RATE_*`, `GETUP_*` | S1: 0.091 falls per robot-minute, half in contact |
| Referee | `READY_*`, `SET_S`, windows, penalties | the S2 rules and the referee's own timings |

Switches set to 0 in `params.py` (circling approach, weak early kicks, slow deflections, roll spread, curved power-4
kicks and others) each match a real measurement on their own but moved full-match results away from the real sim in
joint tests, so the default model leaves them off. Each comment says why.

## How far to trust it

From paired comparisons of the same changes in the surrogate and in the official sim:

- **Aggregates against the official AI**: the surrogate's goal difference for a strong reference team matched the
  real one in size (about +3.2 a match). Use full-match goal difference to rank teams and large changes.
- **Goal-kick clears and long passes from the own half**: the sign agrees. Power 4 rolls stop within about 1 m of
  the real roll; power 6 and up from the box always goes out over the far end line in both.
- **Kick timing and contact switches**: do not rank them here. The surrogate has no kick-command flap, and close
  lined-up kicks run about 0.6 s slow, so changes that make kicks faster look smaller than they are. Use the result
  only to flag a large negative; real drills decide.
- **Long shots (8 to 12 m)**: the surrogate converts more than the real 2%. Do not trust a gain from long shots.
- **Restart passes**: `KICK_SD_TURN` (50 degrees of spray when the taker starts more than `KICK_TURN_DEG` off the
  kick line) fires on most throw-in kick sessions, while real restart kicks are accurate (p90 14 degrees). For
  restart-only episodes, run with `params={"KICK_TURN_DEG": 181}`; open play keeps the spray.
- **Defence, restarts and guards**: usable for ranking options, with real trials to confirm.

When the surrogate and the official sim disagree, the official sim decides. The injector
([../injector](../injector/README.md)) runs the same real moments there.

## Recalibrating

1. Fetch ten or more recent replays: `btt replay list`, then `btt replay fetch ID` for each.
2. `btt surrogate calibrate replays/* --json calib.json`.
3. A constant far from the model is a lead. Change it with `--param` in `btt surrogate run`, and keep it only if full
   matches still agree with the real results above.
