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
# ======================================================================

# Player number that plays goalkeeper unless the GameController names one.
GK_PLAYER_ID = 1

# Ball tracking (see src/observation/kinematics.py)
TRACK_MAX_DT = 0.25            # s; derivative chain reset above this gap
TRACK_TIMEOUT_S = 1.5          # s; PREDICTED -> LOST
TRACK_MAX_SPEED = 8.0          # m/s; association rejected above
TRACK_EMA_ALPHA_V = 0.35       # velocity smoothing (1.0 = raw finite difference)
TRACK_EMA_ALPHA_A = 0.2
BALL_DECEL = 0.4               # m/s^2 rolling friction used for prediction (por verificar en Booster Studio)

# Striker lead on a rolling ball
LEAD_MIN_BALL_SPEED = 0.3      # m/s; below this chase the current position
LEAD_ROBOT_SPEED = 1.2         # m/s assumed robot speed to estimate arrival time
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

# Support positioning
SUPPORT_AHEAD_M = 1.5          # ahead of the ball towards the opponent goal
SUPPORT_LATERAL_M = 2.2        # lateral offset from the ball

# Kick-off short pass target (field coordinates, side chosen at runtime)
KICKOFF_PASS_X = 1.5
KICKOFF_PASS_Y = 2.0

# Striker hysteresis: keep the current striker at least this long unless another
# player is clearly closer to the (predicted) ball.
STRIKER_MIN_HOLD_S = 1.0
STRIKER_SWITCH_GAP_M = 1.0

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
SHOOT_GOAL_ENTER_M = 6.5       # ball-to-goal distance to arm a shot
SHOOT_GOAL_HOLD_M = 7.5
SHOOT_OPEN_ENTER = 0.30        # normalised lateral clearance of the best shot line (1.0 = 1 m free)
SHOOT_OPEN_HOLD = 0.20
SHOOT_ARM_FRAMES = 3
PASS_MIN_DIST_M = 2.0
PASS_MAX_DIST_M = 6.5
PASS_LANE_ENTER_M = 0.9        # min opponent clearance of the pass lane
PASS_LANE_HOLD_M = 0.6
PASS_AHEAD_MIN_M = 0.5         # receiver must be ahead of the ball
PASS_OPP_NEAR_ENTER_M = 1.6    # receiver must be unmarked
PASS_OPP_NEAR_HOLD_M = 1.2
PASS_ARM_FRAMES = 2
PASS_LEAD_M = 0.8              # aim slightly ahead of the receiver
PASS_POWER_MIN = 2.0
PASS_POWER_MAX = 5.0
PASS_POWER_DIST_M = 6.0        # distance at which pass power reaches PASS_POWER_MAX
DRIBBLE_POWER = 2.0            # low-power kick towards goal to advance with the ball
