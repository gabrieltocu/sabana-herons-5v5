"""sabana_herons_v2: Sabana Herons agent for Booster Studio (SoccerSim), 3v3 or 5v5, version 2.

v2 = v1 strategy + the improvements proposed in heron.md section 9 (see README.md):
online calibration, sweeper keeper, defensive cover, clear skill, stricter passing, kick-off fix,
restart release, and the official HSL GameController support (src/hsl_gc, gamecontroller.md).

Entry: ``src/main.py:SabanaHeronsAgent`` (see agent.toml). Team / robot names come
from src/team_config.py (applied to the environment before the framework reads it).

Layers:
- framework/   Booster template plumbing (unchanged): ROS ground truth -> Context, 30 Hz
               loop, SDK backend, GameController JSON.
- observation/ Observation v2 lite: ball + opponent tracking, velocity, prediction.
- sabana/      role coordinator (hysteresis + EMA anchors) and shoot/pass gates.
- heron_player.py  skills; this file: phase dispatch.
- hsl_gc/      official HSL GameController input (UDP 3838 via Booster Studio's relay) and
               the MATCH / GOAL log lines. See gamecontroller.md.
"""

from __future__ import annotations

import logging
from enum import Enum
from types import SimpleNamespace

from . import team_config

team_config.apply_env()

from booster_agent_framework import AgentBase  # noqa: E402

from .framework import debugdraw  # noqa: E402
from .framework.agent import SoccerAgentMixin  # noqa: E402
from .framework.types import KICKING_TEAM_NONE, Context, GameState, SetPlay  # noqa: E402
from .heron_player import HeronPlayer  # noqa: E402
from .hsl_gc import HslGameController, MatchReporter  # noqa: E402
from .hsl_gc.booster_bridge import BoosterRefereeBridge, game_state_to_booster_json  # noqa: E402
from .observation import TrackConfig, WorldModel  # noqa: E402
from .param import *  # noqa: E402,F401,F403
from .sabana import RoleCoordinator, SkillGates  # noqa: E402

_log = logging.getLogger(__name__)

# One UDP listener per agent process, created on activation (never in tests / dry runs).
_gc: HslGameController | None = None
_bridge: BoosterRefereeBridge | None = None
_gc_display: HslGameController | None = None   # set by src/match5v5.py, which applies the GC itself


class Phase(Enum):
    NORMAL = "normal"
    OUR_KICKOFF = "our_kickoff"
    OPP_KICKOFF = "opp_kickoff"
    OUR_SET_PLAY = "our_set_play"
    OPP_SET_PLAY = "opp_set_play"
    READY = "ready"
    STOPPED = "stopped"


def get_phase(context: Context) -> Phase:
    g = context.game
    if g is None:
        return Phase.STOPPED
    if g.state == GameState.READY:
        return Phase.READY
    if g.state == GameState.PLAYING and not g.stopped:
        if g.set_play != SetPlay.NONE and g.kicking_team != KICKING_TEAM_NONE:
            return Phase.OUR_SET_PLAY if g.kicking_team == context.team_id else Phase.OPP_SET_PLAY
        if g.secondary_time > 0 and g.kicking_team != KICKING_TEAM_NONE:
            return Phase.OUR_KICKOFF if g.kicking_team == context.team_id else Phase.OPP_KICKOFF
        return Phase.NORMAL
    return Phase.STOPPED


def init_store(store: SimpleNamespace) -> None:
    store.world = WorldModel(
        TrackConfig(max_dt=TRACK_MAX_DT, timeout=TRACK_TIMEOUT_S, max_speed=TRACK_MAX_SPEED,
                    ema_alpha_v=TRACK_EMA_ALPHA_V, ema_alpha_a=TRACK_EMA_ALPHA_A),
        ball_decel=BALL_DECEL,
        online_calibration=ONLINE_CALIBRATION,
        robot_speed=LEAD_ROBOT_SPEED,
    )
    store.coordinator = RoleCoordinator(
        gk_player_id=GK_PLAYER_ID, hysteresis_frames=ROLE_HYSTERESIS_FRAMES, min_gap=ROLE_MIN_GAP_M,
        ema_alpha_open_lane=EMA_ALPHA_OPEN_LANE, ema_alpha_triangle=EMA_ALPHA_TRIANGLE,
        defense_enter_x=DEFENSE_PHASE_ENTER_X, defense_exit_x=DEFENSE_PHASE_EXIT_X,
        open_ahead=SUPPORT_AHEAD_M, open_lateral=SUPPORT_LATERAL_M,
        triangle_behind=TRIANGLE_BEHIND_M, triangle_lateral=TRIANGLE_LATERAL_M, fallen_cost=FALLEN_COST,
        gk_sweep=GK_SWEEP, gk_sweep_max_x=GK_SWEEP_MAX_X, gk_sweep_margin=GK_SWEEP_MARGIN_M,
        cover_in_defense=COVER_IN_DEFENSE, cover_dist=COVER_DIST_M,
    )
    store.gates = SkillGates(
        fresh_max_age=GATE_FRESH_MAX_AGE_S,
        shoot_goal_enter=SHOOT_GOAL_ENTER_M, shoot_goal_hold=SHOOT_GOAL_HOLD_M,
        shoot_open_enter=SHOOT_OPEN_ENTER, shoot_open_hold=SHOOT_OPEN_HOLD, shoot_arm_frames=SHOOT_ARM_FRAMES,
        pass_min_dist=PASS_MIN_DIST_M, pass_max_dist=PASS_MAX_DIST_M,
        pass_lane_enter=PASS_LANE_ENTER_M, pass_lane_hold=PASS_LANE_HOLD_M, pass_ahead_min=PASS_AHEAD_MIN_M,
        pass_opp_near_enter=PASS_OPP_NEAR_ENTER_M, pass_opp_near_hold=PASS_OPP_NEAR_HOLD_M, pass_arm_frames=PASS_ARM_FRAMES,
        clear_max_x=CLEAR_MAX_X,
    )
    store.prev_phase = None
    store.cur_phase = None
    store.kickoff_taker = None
    store.frame = 0
    store.last_decision = None
    store.restart_ball0 = None      # v2: ball position when an opponent restart began
    store.reporter = MatchReporter(team_config.TEAM_NAME, team_config.OPPONENT_NAME)


class SabanaHeronsAgent(SoccerAgentMixin, AgentBase):
    """SabanaHerons agent (3v3 / 5v5 depending on team_config)."""

    player_class = HeronPlayer

    def init_store(self, store) -> None:
        global _gc, _bridge
        _log.info("%s init_store team=%s robots=%s profile=%s", team_config.TEAM_NAME, team_config.TEAM_ID,
                  team_config.ROBOT_NAMES, STRATEGY_PROFILE)
        init_store(store)
        if _gc is None:
            _gc = HslGameController(**team_config.gc_settings())
            if _gc.start() and _gc.drive_opponent:
                _bridge = BoosterRefereeBridge()

    def on_agent_close(self) -> None:
        global _gc, _bridge
        if _bridge is not None:
            _bridge.stop()
            _bridge = None
        if _gc is not None:
            _gc.stop()
            _gc = None
        super().on_agent_close()

    @staticmethod
    def play(context: Context, players: list[HeronPlayer], store) -> None:
        if not hasattr(store, "world"):
            init_store(store)
        if _gc is not None:
            context = _gc.apply(context)
            for p in players:
                p.context = context
            _gc.maybe_send_status(context, players)
            if _bridge is not None:
                _bridge.update(game_state_to_booster_json(context.game, len(players))
                               if (_gc.active and context.game is not None) else None)
        store.reporter.update(context, "hsl" if (_gc is not None and _gc.active) else "booster")
        store.frame += 1
        world: WorldModel = store.world
        world.update(context)

        phase = _released_restart(get_phase(context), context, store)
        store.prev_phase, store.cur_phase = store.cur_phase, phase

        active: list[HeronPlayer] = []
        for p in players:
            ready = p.ensure_ready()
            if p.is_penalized:
                p.action = "penalized"
                p.stop()
            elif not ready:
                p.action = "fallen" if p.is_fallen else "switching_mode"
            elif p.pose is None:
                p.action = "no_pose"
                p.stop()
            else:
                active.append(p)

        assignment = store.coordinator.update(
            context, world, active, lead_speed=world.robot_speed, lead_max_t=LEAD_MAX_T, lead_min_ball_speed=LEAD_MIN_BALL_SPEED,
        )
        for p in active:
            p.role = assignment.roles.get(p.id, "none")
        gk = next((p for p in active if p.id == assignment.gk_id), None)
        striker = next((p for p in active if p.id == assignment.striker_id), None)
        others = [p for p in active if p is not gk and p is not striker]
        if assignment.gk_sweeping:
            if phase in (Phase.NORMAL, Phase.OUR_SET_PLAY):
                # v2 sweeper keeper: the keeper is the striker; the cover_goal player keeps the goal
                cover = next((p for p in active if p.id == assignment.cover_goal_id), None)
                others = [p for p in active if p is not gk and p is not cover]
                gk = cover
            else:
                # restarts / READY: everyone back to normal duties, the keeper keeps the goal
                striker = next((p for p in active if p.id == assignment.field_striker_id), None)
                others = [p for p in active if p is not gk and p is not striker]

        if phase == Phase.NORMAL or phase == Phase.OUR_SET_PLAY:
            _act_normal(context, store, world, assignment, gk, striker, others, active)
        elif phase == Phase.OUR_KICKOFF:
            _act_our_kickoff(context, store, world, gk, striker, others, active)
        elif phase == Phase.OPP_KICKOFF:
            _act_opp_restart(context, store, world, assignment, gk, striker, others, kickoff=True)
        elif phase == Phase.OPP_SET_PLAY:
            _act_opp_restart(context, store, world, assignment, gk, striker, others, kickoff=False)
        elif phase == Phase.READY:
            store.kickoff_taker = None
            store.gates.reset()
            _act_ready(context, gk, striker, others)
        else:
            store.kickoff_taker = None
            store.gates.reset()
            for p in active:
                p.action = "stopped"
                p.stop()

        _draw_status(context, world, phase, store)
        for p in players:
            _draw_player(p)


# ---------------------------------------------------------------------- v2: restart release


def _released_restart(phase: Phase, context: Context, store) -> Phase:
    """Opponent kick-off / set play: keep the legal distance until the ball has been played.

    The rules let the defending team approach once the ball is in play (it moved), but the referee
    (Booster's or the official GameController) can report the set play for a while after that. v2
    remembers where the ball was when the restart began and switches to normal play as soon as it
    moved more than RESTART_BALL_MOVED_M (heron.md 9.5). The 1.65 m rule itself is kept: Booster's
    referee penalises illegal positioning (30 s penalties were observed in its messages).
    """
    if not RESTART_RELEASE:
        return phase
    ball = context.ball
    if phase in (Phase.OPP_KICKOFF, Phase.OPP_SET_PLAY):
        if store.restart_ball0 is None and ball is not None:
            store.restart_ball0 = (ball.x, ball.y)
        if ball is not None and store.restart_ball0 is not None:
            bx, by = store.restart_ball0
            if ((ball.x - bx) ** 2 + (ball.y - by) ** 2) ** 0.5 > RESTART_BALL_MOVED_M:
                return Phase.NORMAL
        return phase
    store.restart_ball0 = None
    return phase


# ---------------------------------------------------------------------- behaviours


def _act_normal(context, store, world, assignment, gk, striker, others, active) -> None:
    if gk is not None:
        gk.goalkeeper(world)
    if striker is not None:
        decision = store.gates.step(context, world, striker, active)
        store.last_decision = decision
        striker.act_on_decision(world, decision)
    for p in others:
        p.go_to_anchor(assignment.targets.get(p.id), p.role)


def _act_our_kickoff(context, store, world, gk, striker, others, active) -> None:
    if gk is not None:
        gk.goalkeeper(world)
    if striker is None:
        return
    ids = {p.id for p in active}
    if store.kickoff_taker not in ids:
        store.kickoff_taker = striker.id
    taker = next((p for p in active if p.id == store.kickoff_taker), striker)
    f = context.field
    receiver = next((p for p in others if p.role == "open_support"), others[0] if others else None)
    side = 1.0 if (receiver is None or receiver.pose is None or receiver.pose.y >= 0) else -1.0
    taker.action = "kickoff"
    taker.take_kickoff((KICKOFF_PASS_X, side * KICKOFF_PASS_Y))
    for i, p in enumerate(others):
        if p is taker:
            continue
        if p is receiver:
            p.go_to_anchor((-f.circle_radius - 0.6, side * (f.circle_radius + 0.8)), "kickoff:receive")
        else:
            p.go_to_anchor((-f.length / 4.0 - 0.8 * i, -side * (1.5 + 0.8 * i)), "kickoff:hold")


def _act_opp_restart(context, store, world, assignment, gk, striker, others, kickoff: bool) -> None:
    if gk is not None:
        gk.goalkeeper(world)
    f = context.field
    fieldp = [p for p in (striker, *others) if p is not None]
    if kickoff:
        slots = [(-f.circle_radius - 0.6, 0.0), (-f.circle_radius - 1.8, 1.4), (-f.circle_radius - 1.8, -1.4),
                 (-f.length / 4.0 - 1.0, 2.6), (-f.length / 4.0 - 1.0, -2.6)]
        for p, target in zip(fieldp, slots):
            p.action = "opp_kickoff:wall"
            p.walk_to(target, face=0.0, avoid_ball=True, avoid_robots=True)
        return
    # opponent free kick / throw-in / corner: distance rule, stagger between ball and our goal
    for i, p in enumerate(fieldp):
        if p.role in ("defender",) and assignment.targets.get(p.id) is not None:
            p.go_to_anchor(assignment.targets[p.id], "defender")
        else:
            p.keep_distance_from_ball(OPPONENT_RESTART_AVOID_M + 0.3 * i)


def _act_ready(context, gk, striker, others) -> None:
    f = context.field
    g = context.game
    our_kickoff = g is not None and g.kicking_team == context.team_id
    if gk is not None:
        gk.action = "ready:gk"
        gk.walk_to((-f.length / 2.0 + f.goal_area_length, 0.0), face=0.0, avoid_ball=True, avoid_robots=True)
    if striker is not None:
        striker.action = "ready:striker"
        striker.walk_to((-f.circle_radius - (0.0 if our_kickoff else 0.6), 0.0), face=0.0, avoid_ball=True, avoid_robots=True)
    slots = [(-f.length / 4.0, f.circle_radius + 1.0), (-f.length / 4.0, -(f.circle_radius + 1.0)),
             (-f.length / 2.0 + f.penalty_area_length + 0.5, 1.5), (-f.length / 2.0 + f.penalty_area_length + 0.5, -1.5)]
    for p, target in zip(others, slots):
        p.action = f"ready:{p.role}"
        p.walk_to(target, face=0.0, avoid_ball=True, avoid_robots=True)


# ---------------------------------------------------------------------- visualisation


def _draw_status(context, world, phase, store) -> None:
    g = context.game
    state = g.state.value if g is not None else "none"
    p = world.prediction
    shown = _gc or _gc_display
    referee = "HSL-GC" if (shown is not None and shown.active) else "sim-referee"
    txt = f"{team_config.TEAM_NAME} T{context.team_id} [{referee}] phase={phase.value} state={state}"
    if p.valid:
        txt += f" ball_v={p.speed:.2f}m/s {p.status.value} age={p.age:.2f}"
        if p.rolling_towards_own_goal:
            txt += f" ->OWN GOAL in {p.time_to_own_goal_line:.1f}s y={p.y_at_own_goal_line:.2f}"
        debugdraw.arrow(p.x, p.y, p.x + p.vx * 0.5, p.y + p.vy * 0.5, rgb=(1.0, 0.5, 0.0), ns="ball_vel")
        debugdraw.point(p.stop_x, p.stop_y, rgb=(1.0, 0.8, 0.2), scale=0.12, ns="ball_stop")
    d = store.last_decision
    if d is not None and phase == Phase.NORMAL:
        txt += f" skill={d.skill} open={d.shot_opening:.2f} shoot={int(d.shoot_armed)} pass={int(d.pass_armed)}"
    if store.coordinator.assignment.defense_phase:
        txt += " DEFENSE"
    debugdraw.text(0.0, context.field.width / 2.0 + 0.2, txt, rgb=(1.0, 1.0, 0.0), ns="phase")
    for pid, st in world.opponents.items():
        if st.vel_valid and st.speed > 0.2:
            debugdraw.arrow(st.x, st.y, st.x + st.vx * 0.5, st.y + st.vy * 0.5, rgb=(0.3, 0.5, 1.0), ns="opp_vel")


def _draw_player(p: HeronPlayer) -> None:
    if p.pose is None:
        return
    color = {"gk": (0.2, 0.6, 1.0), "gk_sweeper": (1.0, 0.4, 1.0), "cover_goal": (0.2, 0.6, 1.0),
             "striker": (1.0, 0.2, 0.2), "defender": (0.9, 0.9, 0.2), "cover": (1.0, 0.6, 0.1)}.get(p.role, (0.2, 1.0, 0.2))
    if p.is_kicking:
        debugdraw.cube(p.pose.x, p.pose.y, rgb=color, scale=0.38, ns="teammate")
    else:
        debugdraw.point(p.pose.x, p.pose.y, rgb=color, scale=0.3, ns="teammate")
    debugdraw.text(p.pose.x, p.pose.y, f"{p.id}:{p.role}:{p.action}", rgb=(1.0, 0.9, 0.6), ns="teammate_id")
