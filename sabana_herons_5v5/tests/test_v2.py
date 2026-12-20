"""Tests for the v2 mechanisms (README.md section 4). No ROS / SDK needed."""

import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

if "booster_agent_framework" not in sys.modules:          # main.py imports it at module level
    _baf = types.ModuleType("booster_agent_framework")
    _baf.AgentBase = type("AgentBase", (), {"__init__": lambda self, *a, **k: None})
    _baf.AgentFeatures = type("AgentFeatures", (), {"__init__": lambda self, *a, **k: None})
    sys.modules["booster_agent_framework"] = _baf

from src.framework.types import (  # noqa: E402
    ADULT_FIELD_DIMENSIONS, BallState, Context, GameControlState, GameState, Pose2D, RobotState, SetPlay, TeamState,
)
from src.observation import WorldModel  # noqa: E402
from src.sabana import RoleCoordinator, SkillGates  # noqa: E402

DT = 1 / 30.0


class P:
    def __init__(self, pid, x, y):
        self.id = pid
        self.pose = Pose2D(x, y, 0.0)
        self.is_fallen = False
        self.role = "none"


def ctx(t, ball, teammates=None, opponents=None, game=None):
    game = game or GameControlState(teams=(TeamState(team_number=1, goalkeeper=1), TeamState(team_number=2, goalkeeper=1)))
    return Context(now=t, dt=DT, team_id=1, field=ADULT_FIELD_DIMENSIONS, game=game, ball=ball,
                   teammates=teammates or {}, opponents=opponents or {})


# ---------------------------------------------------------------------- 9.7 online calibration

def test_online_deceleration_estimate_converges():
    wm = WorldModel(ball_decel=0.4, online_calibration=True)
    v0, a_true = 3.0, 0.9
    for k in range(int(3.0 / DT)):
        t = k * DT
        v = max(0.0, v0 - a_true * t)
        x = -2.0 + v0 * t - 0.5 * a_true * t * t if v > 0 else -2.0 + v0 * v0 / (2 * a_true)
        wm.update(ctx(t, BallState(x, 0.0, t)))
    assert wm.decel_samples >= 2
    assert wm.ball_decel == pytest.approx(a_true, abs=0.08)


def test_deceleration_ignores_ball_near_robots():
    wm = WorldModel(ball_decel=0.4, online_calibration=True)
    for k in range(int(2.0 / DT)):
        t = k * DT
        x = 2.0 * t - 0.5 * 2.0 * t * t                          # strong "deceleration" ...
        mates = {1: RobotState(1, Pose2D(x + 0.3, 0.0, 0.0), t)}  # ... caused by a robot touching the ball
        wm.update(ctx(t, BallState(x, 0.0, t), teammates=mates))
    assert wm.decel_samples == 0 and wm.ball_decel == 0.4


def test_online_robot_speed_estimate():
    wm = WorldModel(online_calibration=True, robot_speed=1.2)
    for k in range(int(60.0 / DT)):
        t = k * DT
        mates = {1: RobotState(1, Pose2D(-5.0 + 0.7 * (t % 10), 0.0, 0.0), t)}
        wm.update(ctx(t, BallState(3.0, 3.0, t), teammates=mates))
    assert wm.robot_speed == pytest.approx(0.7, abs=0.08)


# ---------------------------------------------------------------------- 9.2 sweeper keeper

def test_sweeper_keeper_takes_the_ball_and_a_field_player_covers_the_goal():
    wm = WorldModel()
    co = RoleCoordinator(gk_sweep=True, gk_sweep_max_x=-3.5, gk_sweep_margin=1.0)
    players = [P(1, -6.2, 0.0), P(2, -1.0, 1.0), P(3, -3.0, -2.0)]
    c = ctx(0.0, BallState(-5.3, 0.4, 0.0))
    wm.update(c)
    a = co.update(c, wm, players)
    assert a.gk_sweeping and a.striker_id == 1 and a.cover_goal_id == 3
    assert a.roles[1] == "gk_sweeper" and a.roles[3] == "cover_goal" and a.roles[2] == "open_support"
    assert a.field_striker_id in (2, 3)
    # ball cleared up-field: past GK_SWEEP_MAX_X + 0.5 the keeper goes back to its goal
    c = ctx(DT, BallState(-2.8, 0.4, DT))
    wm.update(c)
    a = co.update(c, wm, players)
    assert not a.gk_sweeping and a.striker_id != 1 and a.roles[1] == "gk"


def test_no_sweeping_while_a_shot_rolls_at_our_goal():
    wm = WorldModel()
    co = RoleCoordinator(gk_sweep=True)
    players = [P(1, -6.2, 0.0), P(2, -1.0, 1.0), P(3, -3.0, -2.0)]
    a = None
    for k in range(10):                                   # ball rolling at -3 m/s towards our goal
        t = k * DT
        c = ctx(t, BallState(-4.0 - 3.0 * t, 0.2, t))
        wm.update(c)
        a = co.update(c, wm, players)
    assert wm.prediction.rolling_towards_own_goal and not a.gk_sweeping


def test_sweeper_keeper_disabled_is_v1_behaviour():
    wm = WorldModel()
    co = RoleCoordinator()
    players = [P(1, -6.2, 0.0), P(2, -1.0, 1.0), P(3, -3.0, -2.0)]
    c = ctx(0.0, BallState(-5.3, 0.4, 0.0))
    wm.update(c)
    a = co.update(c, wm, players)
    assert not a.gk_sweeping and a.striker_id != 1


# ---------------------------------------------------------------------- 9.3 defensive cover

def test_lone_supporter_covers_the_goal_line_in_defense():
    wm = WorldModel()
    co = RoleCoordinator(cover_in_defense=True, cover_dist=2.5)
    players = [P(1, -6.5, 0.0), P(2, -2.0, 0.0), P(3, 1.0, 2.0)]
    c = ctx(0.0, BallState(-2.5, 1.0, 0.0))
    wm.update(c)
    a = co.update(c, wm, players)
    assert a.defense_phase and a.roles[3] == "cover"
    tx, ty = a.targets[3]
    # on the ball -> own goal (-7, 0) line, 2.5 m from the ball
    assert math.hypot(tx + 2.5, ty - 1.0) == pytest.approx(2.5, abs=0.05)
    cross = (tx + 2.5) * (0 - 1.0) - (ty - 1.0) * (-7.0 + 2.5)
    assert abs(cross) < 0.05


# ---------------------------------------------------------------------- 9.1 clear skill

def test_clear_in_own_half_dribble_in_opponent_half():
    g = SkillGates(clear_max_x=0.0, shoot_goal_enter=8.0, shoot_goal_hold=9.0)
    wm = WorldModel()
    striker = P(2, -3.5, 0.0)
    blockers = {k: RobotState(k, Pose2D(x, y, 0.0), 0.0) for k, (x, y) in enumerate([(-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)], 1)}
    c = ctx(0.0, BallState(-3.0, 0.0, 0.0), opponents=blockers)
    wm.update(c)
    assert g.step(c, wm, striker, [striker]).skill == "clear"
    g2 = SkillGates(clear_max_x=0.0, shoot_goal_enter=3.0, shoot_goal_hold=3.5)
    c = ctx(DT, BallState(1.0, 0.0, DT), opponents=blockers)
    wm.update(c)
    assert g2.step(c, wm, P(2, 0.5, 0.0), []).skill == "dribble"
    assert SkillGates().step(ctx(0.0, BallState(-3.0, 0.0, 0.0), opponents=blockers), wm, striker, []).skill == "dribble"


# ---------------------------------------------------------------------- 9.5 restart release

def test_restart_released_once_ball_moved():
    from src.main import Phase, _released_restart
    store = SimpleNamespace(restart_ball0=None)
    g = GameControlState(state=GameState.PLAYING, set_play=SetPlay.DIRECT_FREE_KICK, kicking_team=2)
    assert _released_restart(Phase.OPP_SET_PLAY, ctx(0.0, BallState(2.0, 1.0, 0.0), game=g), store) == Phase.OPP_SET_PLAY
    assert _released_restart(Phase.OPP_SET_PLAY, ctx(0.1, BallState(2.1, 1.0, 0.1), game=g), store) == Phase.OPP_SET_PLAY
    assert _released_restart(Phase.OPP_SET_PLAY, ctx(0.2, BallState(2.5, 1.0, 0.2), game=g), store) == Phase.NORMAL
    assert _released_restart(Phase.NORMAL, ctx(0.3, BallState(2.5, 1.0, 0.3)), store) == Phase.NORMAL
    assert store.restart_ball0 is None


# ---------------------------------------------------------------------- 9.6 kick-off fix

class _Backend:
    def __init__(self):
        self.mode, self.fall_down_state, self.kicks, self.cmds = "walk", "normal", [], []

    def kick(self, direction, power, bx, by):
        self.kicks.append((direction, power))

    def set_velocity(self, vx, vy, vyaw):
        self.cmds.append((vx, vy, vyaw))

    def release_kick(self):
        pass


def test_kickoff_kicks_at_the_pass_target_not_the_goal():
    from src.heron_player import HeronPlayer
    cfg = SimpleNamespace(team_id=1, robot_names=("robot1",), player_ids=(1,))
    b = _Backend()
    p = HeronPlayer(1, cfg, b)
    target = (1.5, 2.0)
    kick_dir = math.atan2(target[1], target[0])
    # standing 0.3 m behind the ball on the ball -> target line, facing the target
    pose = Pose2D(-0.3 * math.cos(kick_dir), -0.3 * math.sin(kick_dir), kick_dir)
    p.context = ctx(0.0, BallState(0.0, 0.0, 0.0), teammates={1: RobotState(1, pose, 0.0)})
    p.take_kickoff(target)
    assert b.kicks, "expected a kick"
    direction_body, power = b.kicks[-1]
    assert abs(direction_body) < 0.05            # body frame: straight ahead = towards the target
    assert power == pytest.approx(3.0)


# ---------------------------------------------------------------------- ablation profile

def test_strategy_profile_v1_restores_v1_values():
    import subprocess
    code = ("import src.param as p; print(p.STRATEGY_PROFILE, p.DRIBBLE_POWER, p.SHOOT_GOAL_ENTER_M, "
            "p.GK_SWEEP, p.ONLINE_CALIBRATION, p.KICKOFF_FIX, p.CLEAR_MAX_X)")
    run = lambda prof: subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True,
                                      env={**__import__("os").environ, "SOCCER_STRATEGY_PROFILE": prof}).stdout.split()
    assert run("v1") == ["v1", "2.0", "6.5", "False", "False", "False", "None"]
    assert run("v2") == ["v2", "3.0", "8.0", "True", "True", "True", "0.0"]
