"""Central configuration point for strategy tuning.

This module contains tunable strategy, movement, kicking, and obstacle
avoidance parameters. Existing values were moved here from their original
modules; make future parameter adjustments here first.
"""

from __future__ import annotations

import math


# ======================================================================
# Kick power
# ======================================================================

# Player.kick() clamps power to this range. Unsupported values may cause a fall.
KICK_POWER_MIN = 1.0
KICK_POWER_MAX = 10.0

# Kick power during normal play.
KICK_POWER_DEFAULT = 5.0
KICK_POWER_BACKFIELD = 5.0
KICK_POWER_OUR_KICKOFF = 5.0


# ======================================================================
# Player movement control
# ======================================================================

ARRIVE_DIST = 0.15             # Target arrival threshold (m)
OMNI_DIST = 1.0                # Use omnidirectional control below this distance
TURN_THRESHOLD = 0.5           # Turn in place above this heading error (rad)
MAX_LINEAR = 2.0               # Maximum commanded forward speed (m/s)
MAX_ANGULAR = 2.0              # Maximum commanded angular speed (rad/s)
LINEAR_GAIN = 1.5              # Translation proportional gain
ANGULAR_GAIN = 2.0             # Rotation proportional gain


# ======================================================================
# Player kicking and shot planning
# ======================================================================

KICK_ENTER_M = 2.0             # Enter kicking state below this ball distance
KICK_EXIT_M = 2.5              # Leave kicking state above this ball distance
CHASE_BEHIND_M = 0.35          # Distance behind the ball while chasing


# ======================================================================
# Player skill parameters: guarding and support
# ======================================================================

GUARD_FACE_BALL = True
GUARD_THREAT_ENTER_X = -1.0
GUARD_THREAT_EXIT_X = -0.7

SUPPORT_DIST_M = 3.0

# ======================================================================
# Normal-phase strategy
# ======================================================================

ATTACKER_KEEP_DIST_MARGIN_M = 0.3  # Prevent attacker-selection oscillation

FALLEN_COST = 10.0  # Distance penalty assigned to a fallen player (m)


# ======================================================================
# Kickoff and set-play strategy
# ======================================================================

# Kickoff
KICKOFF_STAGE_M = 2.0
KICKOFF_FRONT_MARGIN = 0.1
KICKOFF_LATERAL_TOL = 0.35

CENTER_LEAVE_DIST_M = 0.15 # Distance from center at which the ball counts as moved

OPP_SET_WALL_DIST_M = 2.0 # Blocking distance during an opponent kickoff


# ======================================================================
# Positioning and avoidance
# ======================================================================

OPPONENT_RESTART_AVOID_M = 1.65
CIRCLE_MARGIN_M = 0.3


# ======================================================================
# Kick-target geometry
# ======================================================================

GOAL_TARGET_DEPTH_M = 0.25              # Kick target depth inside the goal (m)

# ======================================================================
# Obstacle geometry
# ======================================================================

BALL_OBSTACLE_RADIUS = 0.5              # Ball obstacle radius (m)
OPPONENT_RADIUS = 0.55                  # Opponent robot radius (m)
TEAMMATE_RADIUS = 0.48                  # Teammate robot radius (m)
SAFETY_MARGIN = 0.22                    # General safety margin (m)

GOAL_DEPTH = 0.6                        # Goal depth used for obstacle modeling (m)
POST_RADIUS = 0.18                      # Goal-post radius (m)
NET_RADIUS = 0.20                       # Goal-net sample radius (m)
NET_STEP = 0.35                         # Goal-net sampling interval (m)

START_IGNORE = 0.0                      # Ignore obstacles near the start (m)
TARGET_IGNORE = 0.0                     # Ignore obstacles near the target (m)

# ======================================================================
# Global path planner (A* grid planner)
# ======================================================================

USE_GLOBAL_PATH_PLANNER = True          # Fall back to local VFH when disabled
GLOBAL_GRID_RESOLUTION_M = 0.35         # Grid cell size; smaller is finer (m)
GLOBAL_FIELD_MARGIN_M = 0.25            # Extra field margin for boundary paths (m)
GLOBAL_OBSTACLE_MARGIN_M = 0.10         # Additional obstacle inflation radius (m)
GLOBAL_PATH_LOOKAHEAD_M = 0.9           # Lookahead distance along the path (m)

# ======================================================================
# Local path planner (VFH direction scan)
# ======================================================================

PLAN_LOOKAHEAD = 1.2                    # Forward probe length (m)
PLAN_CLEARANCE = 0.35                   # Minimum clearance for a candidate (m)
PLAN_STEP = math.radians(15)            # Candidate direction scan step (rad)
PLAN_MAX_OFFSET = math.radians(100)     # Maximum offset from target heading (rad)

# ======================================================================
# Visualization
# ======================================================================

KICK_TARGET_MARK_SIZE_M = 0.18


# ======================================================================
# SabanaHerons additions (Observation v2 world model + roles)
# v2 changes are marked "v2:" with the v1 value and the heron.md section that motivated them.
# ======================================================================

# Player number that plays goalkeeper unless the GameController names one.
GK_PLAYER_ID = 1

# Ball tracking (see src/observation/kinematics.py)
TRACK_MAX_DT = 0.25            # s; derivative chain reset above this gap
TRACK_TIMEOUT_S = 1.5          # s; PREDICTED -> LOST
TRACK_MAX_SPEED = 8.0          # m/s; association rejected above
TRACK_EMA_ALPHA_V = 0.6        # v2: 0.35 -> 0.6. Ground truth is noise-free; less smoothing = less lag (9.7)
TRACK_EMA_ALPHA_A = 0.3        # v2: 0.2 -> 0.3
BALL_DECEL = 0.4               # m/s^2 initial rolling friction; v2 refines it online (ONLINE_CALIBRATION)
ONLINE_CALIBRATION = True      # v2: estimate BALL_DECEL and robot walking speed from observations (9.7)

# Striker lead on a rolling ball
LEAD_MIN_BALL_SPEED = 0.3      # m/s; below this chase the current position
LEAD_ROBOT_SPEED = 1.2         # m/s initial robot speed; v2 refines it online
LEAD_MAX_T = 1.2               # s max lookahead

# Shot selection
SHOT_SAMPLES = 7               # goal-mouth samples evaluated
SHOT_POST_MARGIN_M = 0.35      # keep the aim away from the posts

# Goalkeeper
GK_LINE_OFFSET_M = 0.7         # distance ahead of our goal line
GK_MAX_LATERAL_M = 1.0         # max |y| on the line (goal half width is 1.3)
GK_COME_OUT_GAIN = 0.08        # come out proportional to ball distance
GK_COME_OUT_MAX_M = 1.2
GK_INTERCEPT_MAX_T = 3.5       # s; react when the ball will cross our line sooner than this
GK_CLEAR_DIST_M = 1.8          # m; clear the ball when closer than this inside our area
GK_SWEEP = True                # v2: keeper may become striker in our defensive third (9.2)
GK_SWEEP_MAX_X = -3.5          # v2: ...only while the ball is behind this x (our third of a 14 m field)
GK_SWEEP_MARGIN_M = 1.0        # v2: ...and the keeper is this much closer (cost) than any field player

# Support positioning
SUPPORT_AHEAD_M = 0.8          # v2: 1.5 -> 0.8. Supporter closer to play (9.3)
SUPPORT_LATERAL_M = 2.2        # lateral offset from the ball
COVER_IN_DEFENSE = True        # v2: lone supporter blocks the ball -> goal line in defense (9.3)
COVER_DIST_M = 2.5             # v2: distance from the ball along the ball -> own-goal line

# Kick-off: short pass target (field coordinates, side chosen at runtime)
KICKOFF_PASS_X = 1.5
KICKOFF_PASS_Y = 2.0
KICKOFF_PASS_POWER = 3.0       # v2: the pass is now actually kicked at its target (9.6)
KICKOFF_FIX = True             # v2: False = v1 behaviour (Booster's take_kickoff, kicks at the goal centre)

# Opponent restarts (kick-off, free kick, throw-in, corner, goal kick)
RESTART_BALL_MOVED_M = 0.3     # v2: once the ball moved this far from its restart spot, play normally (9.5)
RESTART_RELEASE = True         # v2: False = v1 behaviour (wait for the referee to end the set play)

# ======================================================================
# Sabana Herons coordinator (from ppo_team_hsl2026_v5_merged.json role_coordinator, metres)
# ======================================================================
ROLE_HYSTERESIS_FRAMES = 7     # frames a new striker candidate must be better
ROLE_MIN_GAP_M = 0.2           # ...by at least this much
EMA_ALPHA_OPEN_LANE = 0.15     # open-support anchor smoothing
EMA_ALPHA_TRIANGLE = 0.10      # off-ball-support anchor smoothing
DEFENSE_PHASE_ENTER_X = -0.3   # ball.x below -> defense phase (off_ball_support becomes defender)
DEFENSE_PHASE_EXIT_X = 0.3
TRIANGLE_BEHIND_M = 2.5
TRIANGLE_LATERAL_M = 1.8

# ======================================================================
# Sabana Herons skill gates (PPOSkillGate pattern, Booster K1 scale)
# ======================================================================
GATE_FRESH_MAX_AGE_S = 0.6     # ball track must be this fresh to arm anything
SHOOT_GOAL_ENTER_M = 8.0       # v2: 6.5 -> 8.0. Shots allowed from just inside our half's edge (9.1)
SHOOT_GOAL_HOLD_M = 9.0        # v2: 7.5 -> 9.0
SHOOT_OPEN_ENTER = 0.30        # normalised lateral clearance of the best shot line (1.0 = 1 m free)
SHOOT_OPEN_HOLD = 0.20
SHOOT_ARM_FRAMES = 3
PASS_MIN_DIST_M = 2.5          # v2: 2.0 -> 2.5 (9.4)
PASS_MAX_DIST_M = 6.5
PASS_LANE_ENTER_M = 1.2        # v2: 0.9 -> 1.2. Fewer, safer passes (9.4)
PASS_LANE_HOLD_M = 0.9         # v2: 0.6 -> 0.9
PASS_AHEAD_MIN_M = 1.0         # v2: 0.5 -> 1.0. Pass only to a clearly advanced receiver
PASS_OPP_NEAR_ENTER_M = 2.2    # v2: 1.6 -> 2.2. Receiver must be clearly unmarked
PASS_OPP_NEAR_HOLD_M = 1.7     # v2: 1.2 -> 1.7
PASS_ARM_FRAMES = 4            # v2: 2 -> 4. The opportunity must persist ~0.13 s
PASS_LEAD_M = 0.8              # aim slightly ahead of the receiver
PASS_POWER_MIN = 2.0
PASS_POWER_MAX = 5.0
PASS_POWER_DIST_M = 6.0        # distance at which pass power reaches PASS_POWER_MAX
DRIBBLE_POWER = 3.0            # v2: 2.0 -> 3.0. Booster's AI kicks at 1.5; 3.0 advances without losing control (9.1)
CLEAR_POWER = 5.0              # v2: new "clear" skill power (template's normal kick power)
CLEAR_MAX_X = 0.0              # v2: behind this x (our half) "clear" replaces "dribble"


# ======================================================================
# Strategy profile (ablation switch)
# "v2" (default): everything above. "v1": restores every v1 value and disables every v2
# mechanism, so v1 and v2 can be compared inside the same code base and the same build.
# Selected by STRATEGY_PROFILE in src/team_config.py or env SOCCER_STRATEGY_PROFILE.
# ======================================================================
V1_PROFILE = {
    "TRACK_EMA_ALPHA_V": 0.35, "TRACK_EMA_ALPHA_A": 0.2, "ONLINE_CALIBRATION": False,
    "GK_SWEEP": False, "SUPPORT_AHEAD_M": 1.5, "COVER_IN_DEFENSE": False,
    "KICKOFF_FIX": False, "RESTART_RELEASE": False,
    "SHOOT_GOAL_ENTER_M": 6.5, "SHOOT_GOAL_HOLD_M": 7.5,
    "PASS_MIN_DIST_M": 2.0, "PASS_LANE_ENTER_M": 0.9, "PASS_LANE_HOLD_M": 0.6, "PASS_AHEAD_MIN_M": 0.5,
    "PASS_OPP_NEAR_ENTER_M": 1.6, "PASS_OPP_NEAR_HOLD_M": 1.2, "PASS_ARM_FRAMES": 2,
    "DRIBBLE_POWER": 2.0, "CLEAR_MAX_X": None,
}


def _selected_profile() -> str:
    import os
    try:
        from .team_config import STRATEGY_PROFILE as configured
    except ImportError:
        configured = "v2"
    return os.environ.get("SOCCER_STRATEGY_PROFILE", configured).strip().lower()


STRATEGY_PROFILE = _selected_profile()
if STRATEGY_PROFILE == "v1":
    globals().update(V1_PROFILE)
elif STRATEGY_PROFILE != "v2":
    raise ValueError(f"unknown STRATEGY_PROFILE {STRATEGY_PROFILE!r} (expected 'v1' or 'v2')")
