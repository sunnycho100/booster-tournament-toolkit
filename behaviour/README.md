# behaviour: test an agent's decisions on real frames

Feeds a real Arena replay to an agent frame by frame, open loop: the world is the replay's, the agent's commands are
recorded and never executed. That answers "what would this agent decide in that exact real situation", fast and on
CPU, for every robot and every frame. On top of it: a rubric reviewer, a case suite of real moments with the
behaviour expected there, an open-loop grader that compares agents on the suite, and a per-robot state audit.

## The adapter

The tools talk to an agent through a small adapter: `reset()` before a replay, and `step(view)` for one frame, which
returns `{player number: (label, kick)}` for the agent's three robots. `label` is a short decision name; `kick` is
None or `(direction, power)` of the kick it commands (direction relative to the body, rad). `view` (from
`views.views`) holds the referee time, game state and score, the ball, both teams' poses (the measured team always
attacks +x), fallen robots and penalties, as an agent would see them (game-controller changes 0.2 s late, falls held
2 s past the get-up).

| Spec | Adapter |
|---|---|
| `example` | `ExampleAdapter`: the robot nearest our goal keeps, the field robot nearest the ball attacks, the other supports |
| `framework:DIR` | an agent on Booster's starter framework (`DIR/src/main.py` `SoccerSimAgent.play`), run unchanged; the label is its `Player.action` |
| `MODULE:CLASS` | your own adapter class |

## The label map

The checks need three kinds: **clear** (a clearing kick), **play** (any other on-ball action) and **idle** (off the
ball), plus roles **keeper**, **support** and **attack** for the flip detectors. `labelmap.json` maps label names to
them by substring (the first kind that matches wins). It covers the starter framework's labels (`attack`, `support`,
`guard:home`, `stopped`, `ready`, `penalized`, ...) and common names. For other agents pass `--labelmap MY_MAP.json`
with the same shape:

```json
{"kinds": [["clear", ["clear", "boot"]], ["idle", ["support", "wait", "home", "stopped"]], ["play", [""]]],
 "roles": {"keeper": ["keeper", "goalie"], "support": ["support"], "attack": ["attack", "striker"]}}
```

## Commands

| Command | Output |
|---|---|
| `btt behaviour labels ADAPTER REPLAY SIDE OUT.json [START-END ...]` | `[[game clock s, {player number: label}], ...]`, the kick in the label as `name (kick DEG deg, pPOWER)` |
| `btt behaviour review REPLAY --us TEAM --out DIR [--labels L \| --adapter A] [--labelmap M]` | `DIR/<game>.md`, `.json` flags, `_clip.json` (a `btt replay clip` spec) |
| `btt behaviour cases OUT.json REPLAY [...] --us TEAM` | the case suite |
| `btt behaviour check CASES.json PREFIX NAME=ADAPTER [...] [--labelmap M] [--procs 1]` | `PREFIX.json` and `PREFIX.md`: pass counts by kind and agent, and the cases a later agent fails |
| `btt behaviour audit REPLAY --us TEAM LABELS.json OUT.md [--labelmap M]` | state errors per robot |

**review** detectors: goals against and near goals (with the flags in their 10 s build-up), slow or failed clears in
our third, a loose ball near our box with nobody on it, our restart lost within 5 s, a soft pass that dies short,
a receiver late to a rolling ball's rest point, their shot with one of ours in poke range and no touch, support on
the crowded side, the keeper off the shot bisector, a field robot in our box on our own restart, a restart kicked at
the deadline, falls with contact; with labels also keeper flips, attacker aim flips and support flips. Each flag
says what happened, the labels at that moment, and the better choice.

**cases** expected behaviour: CLEAR when the ball is dangerous (an opponent within 2 m, an opponent reaching it within
1 s of our nearest robot, their last touch left it in our goal area, or it is in our goal area with an opponent within
3 m), else PLAY (first touch ours, possession kept, no blind clear). Goals against and near goals are always CLEAR.

**check** grades the robot whose decision counts: a CLEAR case passes when it holds a clear or play label at or before
the event and its kick is not aimed into our own goal mouth; a PLAY case passes when, from the event to 3 s after, it
plays the ball and never clears.

**audit** checks: flicker (4 label changes in 2 s), unfocused (nearest to a loose ball, off-ball label, opponent close),
drifting (on-ball label, moving away from a slow ball), lone chase (two of ours near a loose ball, one engaged, they
win it), and on rolling balls whether the robot heads to the ball or to its rest point.

## Worked example

```bash
GAME=$(btt replay fetch latest --out replays)
btt behaviour labels framework:path/to/your-agent $GAME home labels.json
btt behaviour review $GAME --us home --labels labels.json --out rubric
btt behaviour cases cases.json $GAME --us home
btt behaviour check cases.json check MINE=framework:path/to/your-agent EXAMPLE=example
btt behaviour audit $GAME --us home labels.json audit.md
btt replay clip rubric.mp4 rubric/*_clip.json
```

Labels for a whole game take about 20 s of one CPU for a starter-framework agent. Labels match what actually ran only
when the adapter wraps the code that played that game.

## Open loop versus closed loop: a finding

Open-loop checks can reward behaviour that loses in closed loop. In one of our goal-kick changes the open-loop pass
rate on the case suite went up, while closed-loop trials of the same moments in the official sim (btt injector,
several tries each) showed goals against rising from 3% to 36%. The decision passed on the real frame; what it led
to in play does not show there.

So use the two tiers for different jobs:

- `btt behaviour check` and `review` find candidate problems and catch regressions in decisions, cheaply, on every
  case and every game.
- Closed-loop trials decide. Turn the suite into scenes with `btt injector scenes OUT --cases cases.json`, run them for
  both versions, and ship a change only if `btt injector table` shows fewer goals against without a new failure.

## Known limits

- Open loop only: positions come from the replay, so a decision that would change the next frames is graded as if the
  world went on as it really did.
- The world each frame is the replay's ground truth; an agent that relies on its own odometry or filtered estimates
  sees cleaner inputs than it would in play.
- The label detectors are only as good as the label map. Check `lm.kind()` on your labels before reading flip counts.
- Detector thresholds (distances, times) were set on S2 games and are constants at the top of `review.py`.
