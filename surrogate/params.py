"""Surrogate constants, fitted on real games (see CALIBRATION.md). Sources in the comments: S1 = Season 1 replays,
S2 = Season 2 Arena replays and headless official-sim matches, drills = scripted single-robot runs in the official sim,
agent logs = per-frame decision logs of our agents matched to the replays. Switches set to 0 keep the default model;
each records the real measurement it targets. Override any constant per run with Sim(params={...}).
"""

import math

DT = 1 / 30                     # play() rate in the real runtime
MATCH_S = 600.0                 # game clock runs in READY, SET and PLAYING; it stops only during ball placement (S1, S2 events)
HL, HW = 7.0, 4.5
GOAL_HW, GOAL_H = 1.3, 1.8      # rules: goal 2.6 m wide; crossbar 1.8 m (FieldDimensions.goal_height)
GOAL_FRAME = 1                  # goal frame (S2 Arena: a keeper and a field player pinned 10 to 17 s inside a net):
GOAL_DEPTH = 0.6                #   posts, side nets and back net stop robots (radius NET_R), the ball bounces off the posts;
POST_R, POST_E = 0.05, 0.5      #   the nets never meet a live ball (over the end line it is a goal or out already)
NET_R = 0.15                    # robot radius against the frame
POS_ONLY = 0                    # strategy view: no kick resolution. A kicking robot walks straight to the ball and,
                                #   within SKILL_REACH, the ball leaves at once along the commanded direction at the commanded
                                #   power's speed (no start delay, walk-around, settle, spray or miss); no falls
ROLL_MISS_P = 0.0               # contact fit: a kick session that starts on a rolling ball (ROLL_MISS_V or faster)
ROLL_MISS_V, ROLL_MISS_M = 0.3, 1.5   #   from ROLL_MISS_M or farther cannot strike while the ball still rolls, with this chance
                                #   (real sessions make contact 22-30% from 1.5-3 m on a rolling ball; the sim 34-46%)
NET_SLIDE = 0.3                 # a robot pressed against a net or post moves along it at this share of its step (nets hold)
CIRCLE_R = 1.5
R_BALL = 0.11
G = 9.81

# robots (S1 walk, 0.4 s differences)
WALK_FWD, WALK_BACK, WALK_LAT = 1.19, 0.40, 0.53     # p99 forward, p1 backward, p99 lateral (m/s)
TURN_MAX = 2.3                  # rad/s (p99 2.28)
WALK_GAIN = 1.33                # actual / commanded speed: official AI clamps vx at 0.8 and walks at 1.05 to 1.07 m/s (S2)
TURN_GAIN = 1.8                 # its turn clamp is 1.0 rad/s and it turns in place at 1.75 to 1.8 rad/s (S2)
WALK_TAU = 0.20                 # first-order lag of velocity to command (s); standing to 0.5 m/s takes 0.9 s median
WALK_ACC = 1.6                  # m/s^2 cap (accel p99 1.37, braking p1 -1.58)
ROBOT_GAP = 0.25                # minimum centre distance between robots (S1 p1 0.23 m)
PUSH_R = 0.18                   # a walking robot pushes the ball inside this centre distance (S1 ball-robot p1 0.24 m)
PUSH_GAIN = 1.3                 # the pushed ball leaves at this multiple of the robot's speed toward it
PUSH_BLOCK_R = 0.5              # push fit: an opponent within this of the ball, past it, wedges a walking push
                                #   (3D contested pushes go 1 m back 26 to 44%; 0 off was 10 to 13%, 0.5 gives 12 to 36%)
WALK_SWAY = 0.0                 # push fit: a walking robot's position noise (m per sqrt s; 0 off)
WALK_GAIN_LAT = 0.0             # push fit: actual / commanded lateral speed (0: WALK_GAIN, as before)

# kick skill (S1 agent logs: start to contact T = 1.21 + 0.81 d + 0.52 phi, sd 1.37 s; a real agent in Studio:
# 3.4 s median, 0.56 s from within 0.5 m). The robot aligns while it walks; after arriving it only settles briefly.
# 2026-11-19: S2's skill-only real kicks (still ball, no re-aim, no opponent within 2 m; n 75) fit T = 0.46 + 0.80 d +
# 0.92 phi; the drill gives 0.99 + 1.05 d + 0.65 phi (lined up at 0.3 m: 1.2 s against about 0.6). A refit (start 0.10,
# round 40, align 0.70) matched that subset but moved every kick's time to contact off the real overall distribution
# (median 3.53 s against 4.02) and a reference team's goal difference against the official AI away from the real one,
# so it is not used: close lined-up kicks stay about 0.6 s slow, which understates gains from faster kicking
SKILL_START_S = 0.70            # latency before the skill starts walking (VisualKick start); fitted on S1 kick timing
SKILL_SPEED = 1.20              # approach walk speed (m/s); official AI walks up to 1.15 m/s inside the skill
SKILL_FAR_M, SKILL_FAR_SPEED = 2.5, 0.64   # a started kick follows a ball farther than this at 0.64 m/s (S2: real kick
                                # frames with the ball 2.5 m+ away; 21% of kick frames), slower than a normal walk (0.92)
DEFLECT_V_F = 1.0               # real hard strikes from agent logs (power 6+): off their aim by over 45 deg they leave at a
                                #   median 2.2 to 2.6 m/s, on aim 6.9 to 7.3; a deflected strike leaves at DEFLECT_V_F of its speed
                                #   (1 = old: full speed in a random direction)
EARLY_DEFLECT_P = 0.0           # hard strikes within CONTEST_AGE_S of the session start are off their aim 39 to 47% whatever the
                                #   opponent distance (full ones 11% in the open): their deflection chance is at least this (0 = old)
CONTEST_AGE_S, CONTEST_FULL_F = 2.0, 1.0   # CONTEST_BANDS were fitted on all real contacts, early weak touches included; real
                                #   full strikes (over 4 m/s, headless matches) leave over 45 deg off their aim only 15%
                                #   (opponent 0.3 to 0.6 m), 11% (0.6 to 1) and 6% (beyond), the sim 73, 43 and 26%. A strike
                                #   CONTEST_AGE_S or more into its session deflects with CONTEST_FULL_F of the band's chance (1 = old)
KICK_WEAK_S, KICK_WEAK_F = 0.0, 0.4   # real contacts at power 8.5+ from agent logs: within 2 s of the kick command's start
                                #   the ball leaves at 1.7 to 3.2 m/s, after it at 6.3 to 7.1; agents that restart their kick
                                #   command often make 68% of theirs early (others 22%). A hard strike within KICK_WEAK_S of the session start
                                #   leaves at KICK_WEAK_F of its speed (0 = off, the old model's full speed)
SKILL_ROUND_DEG = 70            # waypoint step when walking round the ball (deg); only with SKILL_ARC_R 0 (the old model)
SKILL_ARC_R = 0.0               # circling (real kick sessions from agent logs, still ball off the kick line): the
SKILL_ARC_V = 0.5               #   skill circles the ball the shorter way at SKILL_ARC_R and SKILL_ARC_V until within
SKILL_ARC_DEG = 25.0            #   SKILL_ARC_DEG of the line, held inside the field lines (a ball near the line blocks it);
                                #   real radius 0.83 to 1.0 m, speed 0.45 to 0.55 m/s; 0 = the old waypoint walk
SKILL_BEHIND = 0.25             # stand-off behind the ball along the kick direction (m)
SKILL_SETTLE = 0.35             # settle at the stand-off point before the strike (s)
SKILL_SETTLE_AGAIN = 0.20       # before a repeat strike in the same episode
SKILL_ALIGN_PER_RAD = 0.15      # extra settle per radian of heading still to turn
SKILL_ALIGN_SD = 0.30           # half-normal noise on the settle time (s)
SKILL_REALIGN_DEG = 30          # a direction change larger than this restarts the settle
SKILL_REACH = 0.35              # strike needs the ball within this of the robot centre
SKILL_MAX_BALL_V = 2.0          # cannot strike a ball rolling faster than this (m/s)
SKILL_COOLDOWN = 0.5            # follow-through after a strike (s)

# kick result: two platform policies (S2 drills d1 to d4 and 179 in-game contacts, 2026-11-17)
# power <= 5 is a pass policy: slow, accurate, about +7 deg CCW bias; power >= 6 a shoot policy: fast, lofted, no bias, wide.
# columns: power, effective launch speed (m/s, reproduces the measured free-roll travel with ROLL_A, ROLL_B),
#          direction bias (deg, CCW +), direction sd when aligned and still (deg), lofted peak height range (m) or None
KICK_TABLE = (
    (1.0, 1.60, 9.5, 1.7, None),
    (1.5, 2.32, 8.1, 0.9, None),     # official AI, S2
    (2.0, 2.85, 6.4, 1.1, None),     # drill 8.3 m x 0.76 (the in-game to drill ratio measured at power 5)
    (3.0, 3.06, 7.0, 1.0, None),     # drill 9.3 m x 0.76
    (4.0, 3.14, 8.6, 1.5, None),     # in game (48 far shots): power 5 rolls 7.4 m (p25 7.0, p75 7.9), not the drill's 9.5
    (5.0, 3.14, 7.7, 1.5, None),
    (6.0, 6.90, 0.0, 27.0, None),
    (7.0, 7.80, 0.0, 27.0, (0.4, 0.8)),
    (8.0, 8.70, 0.0, 27.0, (0.4, 0.6)),
    (9.0, 8.20, 0.0, 27.0, (0.5, 0.8)),
    (10.0, 8.50, 0.0, 27.0, (0.4, 0.6)),
)
KICK_SPEED_SD = 0.05            # relative
HARD_MIN_POWER = 8.0            # power 8+ (S2, 672 clean real match kicks of power 6+): the error
HARD_BIAS_R, HARD_BIAS_L = 19.2, -16.9   # is two modes by the side the robot faced at the kick's start, turned right of the
HARD_SD = 12.0                  # target +19.2 deg (n 383), left -16.9 (n 289); side-corrected best setups 7.2 to 7.8 deg abs median
                                # (61% within 10), which sd 12 gives (8.1, 60%); worse setups come from the turn, re-aim, rolling
                                # and contest terms. Powers 6 and 7 keep the table's 27 deg (power 6 has its own, noisy offsets)
# contested strike (S2: 654 real contacts, S9vYY and S9 against the official AI, both teams, both policies): with the
# nearest opponent within 0.3 m of the ball at contact 90 to 94% of kicks leave over 45 deg off their aim (median 118 to
# 154 deg: deflected), within 0.3 to 0.6 m 40 to 75%, 0.6 to 1.0 m 10 to 16%, beyond 1 m 0 to 5% (power 5; the shoot
# policy keeps its 27 deg spread). Deflection probability by band, a little below those shares because the in-flight
# block roll already stops some of them; a deflected kick leaves in a random direction.
CONTEST_BANDS = ((0.3, 0.85), (0.6, 0.55), (1.0, 0.12))   # (nearest opponent distance under, deflection probability)
WEAK_ROLL_P, WEAK_OPP_P, WEAK_F = 0.0, 0.0, 0.6   # kicks under HARD_MIN_POWER: launched at WEAK_F of their speed with p WEAK_ROLL_P
                                #   off a ball rolling over 0.3 m/s, WEAK_OPP_P with an opponent within 0.6 m (the larger; 0 = old).
                                #   Real power-5 kicks (agent logs matched to the replays, n 375) under 2.6 m/s: still ball
                                #   and open 7%, rolling 20% (open) and 26% (contested), still and contested 41%; weak ones 1.7 to 2.1
KICK_SD_ROLLING = 41.0          # ball rolling 0.3 to 1 m/s at contact: median abs error 28 deg (in-game)
KICK_ROLLING_RANDOM_V = 1.0     # faster than this: direction is random (median abs error 92 deg)
KICK_SD_CHANGED = 45.0          # the commanded direction jumped while at the ball (in-game: direction changes during the
                                # approach, median abs 34 deg; body turn over 45 deg, 21 to 31 deg). Smooth re-aiming as the
                                # ball rolls is not penalized: the official AI re-aims every tick and stays within 1 deg (S2)
KICK_CHANGE_DEG, KICK_CHANGE_NEAR = 10.0, 1.0
KICK_COMMIT = 1                 # 1,761 real launches from a still ball (72 Arena replays): once the robot settles at the
                                #   stand-off point (0.35 to 0.7 s before the strike) the direction is fixed, and a later change is
                                #   not taken; the command at contact was 40 deg+ off the one 0.5 s earlier 11 times, and 1 of the 11
                                #   launches went within 20 deg of it. Earlier changes are taken at normal
                                #   accuracy, so KICK_SD_CHANGED applies only with this off (the old model)
KICK_TURN_DEG, KICK_SD_TURN = 60.0, 50.0   # a0 drill: 45 deg approach turn stays accurate, 90 deg gives -40 and -64 deg;
                                           # in-game, shots needing a turn over 60 deg went 0 of 12 on target   # a jump of this many degrees in one command, within this distance (m)
KICK_FALL_P = 0.10              # shoot policy: 2 falls within 1.5 s of about 20 power 8 to 9 kicks (drill 3)
LOFT_FIT = 1                    # 2,505 real launches over power 5.0 (99 Arena replays):
                                #   a strike over power 5.0 (the shoot policy) draws its ball-centre peak height from LOFT_Q by the side
                                #   the target was at the start and whether the ball was still; KICK_TABLE's loft column is then unused.
                                #   Real: about half peak over 0.6 m and a fifth at 1.5 m or more, flat across powers 5.1 to 10, and a
                                #   target 30 deg+ counter-clockwise of the heading (the right-foot pivot) chips most. 0 = the table's loft
LOFT_STILL_V = 0.1              # ball speed at the strike under this: still
LOFT_Q = {                      # (side: +1 target 30 deg+ CCW of the heading at the start, -1 CW, 0 within 30; rolling): 5% quantiles
    (1, 0): (0.11, 0.12, 0.16, 0.23, 0.30, 0.39, 0.47, 0.56, 0.67, 0.80, 0.99, 1.13, 1.27, 1.40, 1.54, 1.64, 1.77, 1.88, 2.02, 2.15, 3.72),   # n 786
    (1, 1): (0.11, 0.11, 0.11, 0.12, 0.13, 0.15, 0.17, 0.19, 0.24, 0.28, 0.34, 0.43, 0.52, 0.71, 0.93, 1.16, 1.38, 1.67, 1.97, 2.21, 4.06),   # n 276
    (-1, 0): (0.11, 0.12, 0.14, 0.19, 0.23, 0.28, 0.33, 0.41, 0.48, 0.61, 0.71, 0.87, 0.94, 1.02, 1.11, 1.19, 1.35, 1.55, 1.78, 2.19, 4.02),  # n 674
    (-1, 1): (0.11, 0.11, 0.11, 0.11, 0.11, 0.12, 0.13, 0.14, 0.15, 0.18, 0.20, 0.26, 0.32, 0.41, 0.57, 0.74, 0.96, 1.12, 1.43, 1.83, 2.53),  # n 246
    (0, 0): (0.11, 0.11, 0.12, 0.13, 0.15, 0.18, 0.24, 0.29, 0.33, 0.43, 0.50, 0.58, 0.72, 0.87, 1.16, 1.30, 1.47, 1.63, 1.86, 2.42, 4.05),   # n 365
    (0, 1): (0.11, 0.11, 0.11, 0.11, 0.11, 0.12, 0.13, 0.14, 0.15, 0.17, 0.19, 0.22, 0.25, 0.27, 0.34, 0.45, 0.55, 0.67, 1.23, 1.66, 2.66),   # n 158
}
KICK_DIR_BIAS = None            # None = per-power bias from KICK_TABLE; a number (rad) overrides it for every power
KICK_CURVE = 0                  # 1: power 3.5 to 4.5 kicks off a still ball launch and bend as the real 3D ones (
                                #   816 keeper kicks and the field players' power-4 kicks): lateral offset from the aim line a d + b d^2
                                #   by the aim in the kicker's team frame (+ left), so the launch is atan(a) off the aim and the path
                                #   turns 2b rad a metre; aims outside the table keep KICK_TABLE's bias and roll straight (0 = old)
CURVE_TABLE = ((-30, 0.120, -0.0194), (-20, 0.028, -0.0121), (-10, -0.148, 0.0313), (0, 0.172, 0.0089), (10, 0.134, 0.0218),
               (20, 0.068, 0.0295), (30, 0.089, 0.0218), (40, 0.042, -0.0020))   # (aim deg, a, b); -10 from 9 kicks only


def curve_ab(direction, team):
    """(a, b) of CURVE_TABLE for a field-frame kick direction by team 1 or 2, or None outside the table."""
    deg = math.degrees(math.remainder(direction - (0.0 if team == 1 else math.pi), math.tau))
    rows = CURVE_TABLE
    if not rows[0][0] <= deg <= rows[-1][0]:
        return None
    (d0, a0, b0), (d1, a1, b1) = next((r, q) for r, q in zip(rows, rows[1:]) if r[0] <= deg <= q[0])
    w = (deg - d0) / (d1 - d0)
    return a0 + w * (a1 - a0), b0 + w * (b1 - b0)


def kick_row(power):
    """Linear interpolation in KICK_TABLE; the shoot policy starts strictly above 5.0 (real launches at 5.01 to 5.5 leave at
    5.6 m/s like power 6, against 2.6 at 5.0)"""
    rows = KICK_TABLE
    if power <= rows[0][0]:
        return rows[0]
    for lo, hi in zip(rows, rows[1:]):
        if lo[0] <= power <= hi[0]:
            if lo[0] <= 5.0 < hi[0]:                                  # policy switch: no blending across it
                return lo if power <= 5.0 else hi
            f = (power - lo[0]) / (hi[0] - lo[0])
            mix = lambda i: lo[i] + f * (hi[i] - lo[i])
            return (power, mix(1), mix(2), mix(3), hi[4] if f > 0.5 else lo[4])
    return rows[-1]


def kick_speed(power):
    return kick_row(power)[1]


# ball (S1)
ROLL_A, ROLL_B = 0.39, 0.14     # dv/dt = -(a + b v), fitted on 66 S2 free rolls (drills and a headless match), error 0.28 m;
                                # S1 fit 0.16, 0.305
BOUNCE_E, BOUNCE_KEEP = 0.65, 0.73
ROLL_MU, ROLL_SD = 0.0, 0.0     # each kick's rolling deceleration x exp(MU + SD z) (0, 0 = old, one fixed roll). Real match rolls
                                #   (headless matches, censored at touches and lines): launch 2.9 to 3.4 m/s, n 628, still
                                #   rolling at 5, 6, 7, 8 m 86, 69, 47, 21% (fixed roll 100, 100, 70, 20); 0.08, 0.24 gives 90, 68, 43,
                                #   25 and on launch 2.0 to 2.8 (n 1,422) 93, 67, 38, 16 at 3 to 6 m against real 89, 75, 42, 15
BLOCK_P0, BLOCK_R = 0.38, 0.50  # a low ball passing a robot is blocked with p = P0 (1 - d / R), baseline removed
BLOCK_MAX_Z = 0.60              # balls above this pass over
BLOCK_AWAY = 0                  # 1: a keeper's block never leaves the ball heading toward its own goal, 2: any robot's (0 = old).
                                #   Real (3,775 headless-match kicks): 5.0% of saves and 0.8% of blocks are followed by the
                                #   shooter's goal within 5 s; the sim's grazing blocks carry on at 10 to 50% speed into the goal
                                # Block response (a blocked ball carries on at 10 to 50% speed unless it was heading into the
                                # robot) kept on 2026-11-19: 44 real blocks turn the ball a median 47 to 77 deg and keep 56 to
                                # 72% speed, but a straight-back rebound and the real turns both raised goals
                                # against the official AI to 1.5 a match (carry-on 1.1, real 0.2) with no better fit elsewhere
SLOW_BALL_V = 3.0               # below this a robot has time to react: slow-ball block (fitted on S2 matches)
SLOW_KEEPER_R, SLOW_FIELD_P0, SLOW_FIELD_R = 0.6, 0.2, 1.0   # 2026-11-18: refit with blocks rolled at the closest
                                # approach (374 S2 kicks at 1 to 3 m/s: 13.1% goals vs 13.4% real);
                                # was 0.9, 0.6, 0.8 under the old first-entry roll
MED_BALL_V = 5.5                # launch speed 3.0 to 5.5 (the pass policy's power 4 and 5): medium-ball block, fitted by
MED_KEEPER_R, MED_FIELD_P0, MED_FIELD_R = 1.9, 0.2, 0.4   # refit on 368 open-play kicks from 50 clean
                                # S2 headless runs (2026-11-18): 29.9% goals against 30.4% real (was 45.4% with the fast-ball
                                # block). The keeper reach is effective: it steps into a 3 m/s ball's path during the flight.
                                # Every block class is chosen by the flight's launch speed, as all the fits are.
BLOCK_MIN_V = 0.2               # slow rolls are blocked too (was 1.0: the official AI's power-1.5 rolls passed keepers untouched)
KEEPER_ZONE = (2.0, 2.0)        # a robot within 2.0 m of its own goal line and |y| < 2 m blocks as a keeper
KEEPER_P0, KEEPER_R, KEEPER_MAX_Z = 1.0, 0.6, 1.5   # fitted on the 216 S1 shots on frame (shot replay,
                                                   # field players held at the general model); goal rate 41.6% vs 41.7% real
KEEPER_FAST_FROZEN = 1          # flights launched at MED_BALL_V or faster: a keeper blocks where it stood at the kick. In six real
                                # matches both keepers stood 0.8 to 0.9 m (median) off a fast shot's line at
                                # the kick and passed it at 1.0 m in flight; surrogate keepers walked into the path (0.14 to
                                # 0.26 m), so 2 of 26 such shots scored against 6 of 12 real

# falls (S1: 0.091 per robot-minute; half within 0.7 m of another robot, which is 11% of the time)
FALL_RATE_CONTACT = 0.0067      # per second while another robot is within 0.7 m
FALL_RATE_ALONE = 0.0016        # per second while walking (0.00088 over all time; robots walk 54% of live time)
GETUP_FAIL_P = 0.25            # S1: 25 fallen-robot penalties from 78 falls, so about a quarter never get up within 10 s
GETUP_S = 4.4                   # get_up() to upright (onset to upright 5.4 s median with about 1 s reaction)
WALK_MODE_S = 0.3               # request_mode("walk") to walk mode

# referee (rules plus S1 timings)
READY_MAX_S, READY_STABLE_S, STABLE_V = 45.0, 9.0, 0.05   # rule: 5 s stable; 9 s reproduces the real 20 s READY after goals
                                                          # (the referee's stability test is stricter than this speed threshold)
SET_S = 4.9
PLACEMENT_S = 3.0
KICKOFF_WINDOW_S, RESTART_WINDOW_S = 10.0, 45.0
RESTART_KEEP = 1.45
KICKOFF_SOLO_M = 0.5            # G-05
STUCK_S = 30.0                  # R-08 dropped ball
PENALTY_S = 30.0
FORCED_T1_PER_MIN = 0.0         # experiment (off by default): forced 30 s removals per minute of live play for team 1 and 2,
FORCED_T2_PER_MIN = 0.0         # like referee penalties; with FORCED_T*_DOUBLE_P two robots go at once (1v3). duel.py maps
FORCED_T1_DOUBLE_P = 0.0        # FORCED_A_PER_MIN, FORCED_B_PER_MIN and FORCED_A_DOUBLE_P onto the teams; at least one
FORCED_T2_DOUBLE_P = 0.0        # robot always stays on the field
FALLEN_PENALTY_S = 10.0         # M-04
IDLE_S, IDLE_PATH, IDLE_BALL = 10.0, 0.3, 3.0   # M-05 ("almost still" is undefined: path under 0.3 m in 10 s)
SET_MOVE_M, STOP_MOVE_M = 0.15, 0.30            # M-01 per 1 s, M-02 per 2 s
STOP_GRACE_S = 1.5              # M-02 (S2 referee code, stopped_motion.py): motion in the first 1.5 s of a stop is ignored, then
                                # 0.3 m of path or excursion in a rolling 2 s window (partial windows count) is a penalty
THROW_IN_INDIRECT = True        # throw-ins and goal kicks are indirect, as the online referee rules (a goal with only the
                                # taker touching does not count); corners score directly (S2, 2026-11-19; was all restarts)
GOAL_KICK_SPOT = (6.0, 2.0)
CORNER_SPOT = (6.95, 4.45)
THROW_IN_Y = 4.45
