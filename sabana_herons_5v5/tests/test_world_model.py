"""Unit tests for the SabanaHerons world model (run on any machine, no ROS/SDK).

    cd booster_studio_agent/SabanaHerons && python3 -m pytest tests -q
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.framework.types import ADULT_FIELD_DIMENSIONS, BallState, Context, Pose2D, RobotState  # noqa: E402
from src.observation import TrackStatus, WorldModel  # noqa: E402

DT = 1 / 30.0


def ctx_at(t, ball, opponents=None):
    return Context(now=t, dt=DT, team_id=1, field=ADULT_FIELD_DIMENSIONS, game=None, ball=ball,
                   teammates={}, opponents=opponents or {})


def test_static_ball_has_near_zero_velocity():
    wm = WorldModel()
    for k in range(40):
        t = k * DT
        wm.update(ctx_at(t, BallState(x=2.0, y=0.5, last_seen_at=t)))
    p = wm.prediction
    assert p.valid and p.status == TrackStatus.MEASURED
    assert p.speed < 0.05
    assert not p.rolling_towards_own_goal


def test_rolling_ball_velocity_and_own_goal_crossing():
    wm = WorldModel(ball_decel=0.0)  # no friction -> analytic check
    vx, vy = -2.0, 0.3
    for k in range(60):
        t = k * DT
        wm.update(ctx_at(t, BallState(x=-2.0 + vx * t, y=0.0 + vy * t, last_seen_at=t)))
    p = wm.prediction
    assert p.valid
    assert abs(p.vx - vx) < 1e-6 and abs(p.vy - vy) < 1e-6
    t_now = 59 * DT
    x_now, y_now = -2.0 + vx * t_now, vy * t_now
    expected_t = (x_now - (-7.0)) / -vx
    assert abs(p.time_to_own_goal_line - expected_t) < 1e-6
    assert abs(p.y_at_own_goal_line - (y_now + vy * expected_t)) < 1e-6
    assert p.rolling_towards_own_goal  # crossing y is within the goal (+0.4 margin)


def test_ball_missing_frames_is_predicted_then_lost():
    wm = WorldModel()
    for k in range(20):
        t = k * DT
        wm.update(ctx_at(t, BallState(x=1.0 * t, y=0.0, last_seen_at=t)))
    t_last = 19 * DT
    wm.update(ctx_at(t_last + 0.5, None))
    assert wm.ball.status == TrackStatus.PREDICTED
    assert wm.ball.age == pytest.approx(0.5)
    assert wm.prediction.valid
    wm.update(ctx_at(t_last + 5.0, None))
    assert wm.ball.status == TrackStatus.LOST
    assert not wm.prediction.valid


def test_same_stamp_is_not_a_new_measurement():
    wm = WorldModel()
    ball = BallState(x=0.0, y=0.0, last_seen_at=0.0)
    wm.update(ctx_at(0.0, ball))
    wm.update(ctx_at(0.2, ball))  # same last_seen_at -> predict, not a duplicate-dt reject
    assert wm.ball.status == TrackStatus.PREDICTED
    assert wm.ball.age == pytest.approx(0.2)


def test_friction_prediction_stops():
    wm = WorldModel(ball_decel=1.0)
    for k in range(30):
        t = k * DT
        wm.update(ctx_at(t, BallState(x=2.0 * t, y=0.0, last_seen_at=t)))
    p = wm.prediction
    assert p.speed == pytest.approx(2.0, abs=1e-6)
    # stops after v^2/(2a) = 2 m
    assert p.stop_x == pytest.approx(p.x + 2.0, abs=1e-6)
    far = wm.ball_position_at(10.0)
    assert far[0] == pytest.approx(p.stop_x, abs=1e-6)


def test_opponent_velocity_tracked():
    wm = WorldModel()
    for k in range(40):
        t = k * DT
        opp = {1: RobotState(player_id=1, pose=Pose2D(3.0 - 0.8 * t, 1.0, 0.0), last_seen_at=t),
               2: RobotState(player_id=2, pose=None, last_seen_at=0.0)}
        wm.update(ctx_at(t, BallState(x=0.0, y=0.0, last_seen_at=t), opp))
    assert wm.opponents[1].vel_valid
    assert abs(wm.opponents[1].vx + 0.8) < 1e-6
    assert wm.opponents[2].status == TrackStatus.LOST
    assert wm.nearest_opponent(0.0, 1.0)[0] == 1
