"""Tests for the Sabana Herons coordinator and skill gates (no ROS / SDK)."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.framework.types import ADULT_FIELD_DIMENSIONS, BallState, Context, GameControlState, Pose2D, RobotState, TeamState  # noqa: E402
from src.observation import WorldModel  # noqa: E402
from src.sabana import RoleCoordinator, SkillGates  # noqa: E402

DT = 1 / 30.0


class P:
    def __init__(self, pid, x, y):
        self.id = pid
        self.pose = Pose2D(x, y, 0.0)
        self.is_fallen = False
        self.role = "none"


def ctx(t, ball, opponents=None, gk=1):
    game = GameControlState(teams=(TeamState(team_number=1, goalkeeper=gk), TeamState(team_number=2, goalkeeper=1)))
    return Context(now=t, dt=DT, team_id=1, field=ADULT_FIELD_DIMENSIONS, game=game, ball=ball, teammates={}, opponents=opponents or {})


def test_roles_gk_striker_supports_and_hysteresis():
    wm = WorldModel()
    co = RoleCoordinator(hysteresis_frames=7, min_gap=0.2)
    players = [P(1, -6.0, 0.0), P(2, -1.0, 0.0), P(3, -3.0, 1.0), P(4, -4.0, -2.0), P(5, -5.0, 2.0)]
    c = ctx(0.0, BallState(0.0, 0.0, 0.0))
    wm.update(c)
    a = co.update(c, wm, players)
    assert a.gk_id == 1 and a.striker_id == 2
    assert a.roles[3] == "open_support" and a.roles[4] == "off_ball_support" and a.roles[5] == "defender"
    # player 3 becomes clearly closer: needs 7 consecutive frames before taking over
    players[3 - 1].pose = Pose2D(0.5, 0.0, 0.0)
    for k in range(6):
        a = co.update(ctx(k * DT, BallState(0.0, 0.0, k * DT)), wm, players)
        assert a.striker_id == 2
    a = co.update(ctx(7 * DT, BallState(0.0, 0.0, 7 * DT)), wm, players)
    assert a.striker_id == 3


def test_defense_phase_hysteresis_turns_off_ball_into_defender():
    wm = WorldModel()
    co = RoleCoordinator()
    players = [P(1, -6.0, 0.0), P(2, -1.0, 0.0), P(3, -3.0, 1.0), P(4, -4.0, -2.0)]
    a = co.update(ctx(0.0, BallState(-1.0, 0.0, 0.0)), wm, players)
    assert a.defense_phase and "defender" in a.roles.values()
    a = co.update(ctx(DT, BallState(0.1, 0.0, DT)), wm, players)  # between -0.3 and 0.3: hold
    assert a.defense_phase
    a = co.update(ctx(2 * DT, BallState(0.5, 0.0, 2 * DT)), wm, players)
    assert not a.defense_phase and "off_ball_support" in a.roles.values()


def test_targets_are_inside_field_and_smoothed():
    wm = WorldModel()
    co = RoleCoordinator()
    players = [P(1, -6.0, 0.0), P(2, -1.0, 0.0), P(3, -3.0, 1.0), P(4, -4.0, -2.0)]
    prev = None
    for k in range(30):
        b = BallState(2.0 + 0.1 * k, 3.5 if k % 2 else -3.5, k * DT)  # jittering ball
        a = co.update(ctx(k * DT, b), wm, players)
        for pid, (x, y) in a.targets.items():
            assert abs(x) <= 7.0 and abs(y) <= 4.5
        t3 = a.targets[3]
        if prev is not None:
            assert math.hypot(t3[0] - prev[0], t3[1] - prev[1]) < 1.5  # EMA limits the jump
        prev = t3


def test_shoot_gate_arms_only_when_lane_is_open():
    wm = WorldModel()
    g = SkillGates(shoot_arm_frames=3)
    striker = P(2, 3.0, 0.0)
    mates = [P(1, -6.0, 0.0), striker, P(3, 4.0, 2.5)]
    striker.role, mates[2].role = "striker", "open_support"
    blocked = {i + 1: RobotState(i + 1, Pose2D(5.5, y, 0.0), 0.0) for i, y in enumerate((-0.75, -0.25, 0.25, 0.75))}
    for k in range(5):
        c = ctx(k * DT, BallState(3.5, 0.0, k * DT), blocked)
        wm.update(c)
        d = g.step(c, wm, striker, mates)
    assert not d.shoot_armed
    open_ = {1: RobotState(1, Pose2D(1.0, 3.5, 0.0), 0.0)}
    for k in range(5, 10):
        c = ctx(k * DT, BallState(3.5, 0.0, k * DT), open_)
        wm.update(c)
        d = g.step(c, wm, striker, mates)
    assert d.shoot_armed and d.skill == "shoot"


def test_pass_gate_prefers_unmarked_teammate_ahead_when_shot_blocked():
    wm = WorldModel()
    g = SkillGates()
    striker = P(2, -1.0, 0.0)
    receiver = P(3, 2.5, 3.2)
    receiver.role = "open_support"
    mates = [P(1, -6.0, 0.0), striker, receiver]
    mates[0].role = "gk"
    blocked = {1: RobotState(1, Pose2D(3.0, 0.0, 0.0), 0.0), 2: RobotState(2, Pose2D(3.0, 0.6, 0.0), 0.0), 3: RobotState(3, Pose2D(3.0, -0.6, 0.0), 0.0)}
    d = None
    for k in range(6):
        c = ctx(k * DT, BallState(-0.5, 0.0, k * DT), blocked)
        wm.update(c)
        d = g.step(c, wm, striker, mates)
    assert d.pass_armed and d.pass_target_id == 3 and d.skill == "pass"
    # stale ball -> nothing armed
    c = ctx(5.0, None, blocked)
    wm.update(c)
    c2 = ctx(5.0, BallState(-0.5, 0.0, 5 * DT), blocked)  # old stamp, no new measurement
    wm.update(c2)
    d = g.step(c2, wm, striker, mates)
    assert not d.ball_fresh and not d.shoot_armed and not d.pass_armed
