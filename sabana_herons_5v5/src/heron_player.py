"""SabanaHerons player skills built on top of the Booster template Player.

Skills (team-relative field coordinates, +x opponent goal, metres):
- goalkeeper(world): goal-line positioning, velocity-based interception, clearance.
- finish_ball(world, target, power, label): chase the predicted ball and kick at `target`
  with `power` (used for shoot / pass / clear / dribble by the gate decision).
- take_kickoff(target): v2 fix (heron.md 9.6): stage behind the ball on the ball -> target line and
  kick AT the target (Booster's Player.take_kickoff always kicked at the goal centre).
- go_to_anchor(target, label): supporter / defender positioning facing the ball.
- keep_distance_from_ball(d): opponent set-play rule (>= 1.65 m).
"""

from __future__ import annotations

import logging
import math
from typing import Optional

from .framework import debugdraw
from .param import *  # noqa: F401,F403
from .player import Player, _behind_ball
from .utils.geom import angle_to, clamp, dist, opponent_goal, own_goal

_log = logging.getLogger(__name__)


class HeronPlayer(Player):
    """Template Player + SabanaHerons skills. Instantiated by the framework."""

    def __init__(self, player_id: int, config, _backend) -> None:
        super().__init__(player_id, config, _backend)
        self.role: str = "none"
        self._gk_intercepting: bool = False

    # ------------------------------------------------------------------ helpers
    def _clamp_in_field(self, x: float, y: float, margin: float = 0.3) -> tuple[float, float]:
        f = self.context.field if self.context is not None else None
        if f is None:
            return x, y
        return clamp(x, -f.length / 2 + margin, f.length / 2 - margin), clamp(y, -f.width / 2 + margin, f.width / 2 - margin)

    def choose_shot_target(self, world) -> tuple[float, float]:
        """Aim at the goal sample least covered by opponents (Booster goal-post-angle idea + lane clearance)."""
        ctx = self.context
        ball = ctx.ball if ctx is not None else None
        if ctx is None or ball is None:
            return (7.0, 0.0)
        f = ctx.field
        gx = f.length / 2.0 + GOAL_TARGET_DEPTH_M
        half = f.goal_width / 2.0 - SHOT_POST_MARGIN_M
        n = max(3, SHOT_SAMPLES)
        best_t, best_score = (gx, 0.0), -1.0
        for i in range(n):
            ty = -half + 2 * half * i / (n - 1)
            sx, sy = ball.x, ball.y
            dx, dy = gx - sx, ty - sy
            seg = math.hypot(dx, dy)
            if seg < 1e-6:
                continue
            ux, uy = dx / seg, dy / seg
            score = 10.0
            for r in ctx.opponents.values():
                if r.pose is None:
                    continue
                rx, ry = r.pose.x - sx, r.pose.y - sy
                along = rx * ux + ry * uy
                if along <= 0.0 or along >= seg:
                    continue
                score = min(score, abs(-rx * uy + ry * ux))
            score -= 0.05 * abs(ty) / max(half, 1e-6)
            if score > best_score:
                best_score, best_t = score, (gx, ty)
        debugdraw.point(best_t[0], best_t[1], rgb=(1.0, 0.0, 1.0), scale=0.15, ns="shot_target")
        return best_t

    # ------------------------------------------------------------------ ball skills
    def finish_ball(self, world, target: tuple[float, float], power: float, label: str = "attack") -> None:
        """Chase the (predicted) ball and kick it towards `target` with `power`."""
        ctx = self.context
        ball = ctx.ball if ctx is not None else None
        if ball is None or self.pose is None:
            self.action = f"{label}:no_ball"
            self.stop()
            return
        d = dist(self.pose.x, self.pose.y, ball.x, ball.y)
        self._kicking = d <= (KICK_EXIT_M if self._kicking else KICK_ENTER_M)
        if self._kicking:
            self.action = f"{label}:kick"
            self.kick(angle_to(ball.x, ball.y, *target), power)
            return
        self.release_kick()
        chase_x, chase_y = ball.x, ball.y
        pred = world.prediction if world is not None else None
        if pred is not None and pred.valid and pred.speed >= LEAD_MIN_BALL_SPEED:
            robot_speed = getattr(world, "robot_speed", LEAD_ROBOT_SPEED)   # v2: measured online
            t_lead = clamp(d / max(0.3, robot_speed), 0.0, LEAD_MAX_T)
            px, py = world.ball_position_at(t_lead) or (ball.x, ball.y)
            chase_x, chase_y = self._clamp_in_field(px, py)
            debugdraw.point(chase_x, chase_y, rgb=(1.0, 0.6, 0.0), scale=0.15, ns="ball_lead")
        self.action = f"{label}:chase"
        self.walk_to(_behind_ball(chase_x, chase_y, target, CHASE_BEHIND_M), avoid_robots=(d > 1.5))

    def act_on_decision(self, world, decision) -> None:
        """Execute the gate decision: shoot / pass / dribble."""
        ctx = self.context
        ball = ctx.ball if ctx is not None else None
        if ball is None:
            self.action = "striker:no_ball"
            self.stop()
            return
        if decision.skill == "shoot":
            self.finish_ball(world, self.choose_shot_target(world), KICK_POWER_DEFAULT, "shoot")
        elif decision.skill == "pass" and decision.pass_target is not None:
            tx, ty = decision.pass_target
            # lead the receiver a little towards the goal and scale power with distance
            tx = min(tx + PASS_LEAD_M, ctx.field.length / 2 - 1.0)
            d = dist(ball.x, ball.y, tx, ty)
            power = clamp(PASS_POWER_MIN + (d / PASS_POWER_DIST_M) * (PASS_POWER_MAX - PASS_POWER_MIN), PASS_POWER_MIN, PASS_POWER_MAX)
            debugdraw.line([(ball.x, ball.y), (tx, ty)], rgb=(0.2, 1.0, 0.6), ns="pass_lane")
            self.finish_ball(world, (tx, ty), power, f"pass>{decision.pass_target_id}")
        elif decision.skill == "clear":
            # v2: own half, nothing better available -> move the ball far from our goal
            self.finish_ball(world, self.choose_shot_target(world), CLEAR_POWER, "clear")
        else:
            # dribble: moderate kick towards the open goal side, keeps possession while advancing
            target = self.choose_shot_target(world)
            self.finish_ball(world, target, DRIBBLE_POWER, "dribble")

    # ------------------------------------------------------------------ kick-off (v2 fix)
    def take_kickoff(self, kick_target=None) -> None:
        """Stage behind the ball on the ball -> target line, then kick AT the target.

        Booster's Player.take_kickoff stages for `kick_target` but then calls attack(), whose
        plan_kick() ignores the target and shoots at the goal centre, so v1's short kick-off pass
        never happened (heron.md 9.6).
        """
        if not KICKOFF_FIX:
            return super().take_kickoff(kick_target)      # v1 profile: original Booster behaviour
        ctx = self.context
        ball = ctx.ball if ctx is not None else None
        if ball is None or self.pose is None:
            self.stop()
            return
        if kick_target is None:
            kick_target = opponent_goal(ctx)
        kick_dir = angle_to(ball.x, ball.y, *kick_target)
        c, s_ = math.cos(kick_dir), math.sin(kick_dir)
        rel_x, rel_y = self.pose.x - ball.x, self.pose.y - ball.y
        behind = rel_x * c + rel_y * s_                     # < 0: on our side of the ball
        lateral = abs(-rel_x * s_ + rel_y * c)
        if not self._kicking and (behind > KICKOFF_FRONT_MARGIN or lateral > KICKOFF_LATERAL_TOL):
            self.release_kick()
            self.action = "kickoff:stage"
            self.walk_to((ball.x - c * KICKOFF_STAGE_M, ball.y - s_ * KICKOFF_STAGE_M), face=kick_dir, avoid_ball=True)
            return
        self.finish_ball(None, kick_target, KICKOFF_PASS_POWER, "kickoff")

    # ------------------------------------------------------------------ goalkeeper
    def goalkeeper(self, world) -> None:
        ctx = self.context
        if ctx is None or self.pose is None:
            self.action = "gk:stop"
            self.stop()
            return
        f = ctx.field
        gx, gy = own_goal(ctx)
        line_x = gx + GK_LINE_OFFSET_M
        ball = ctx.ball
        pred = world.prediction if world is not None else None
        face = 0.0

        if ball is None:
            target = (line_x, 0.0)
            self.action = "gk:home"
        else:
            face = angle_to(self.pose.x, self.pose.y, ball.x, ball.y)
            d_ball = dist(self.pose.x, self.pose.y, ball.x, ball.y)
            in_own_area = ball.x < gx + f.penalty_area_length and abs(ball.y) < f.penalty_area_width / 2
            nearest_mate = min(
                (dist(r.pose.x, r.pose.y, ball.x, ball.y) for pid, r in ctx.teammates.items() if pid != self.id and r.pose is not None),
                default=math.inf,
            )
            if in_own_area and d_ball < GK_CLEAR_DIST_M and d_ball <= nearest_mate:
                # clear towards the side farther from the nearest opponent
                side = 1.0
                opp = world.nearest_opponent(ball.x, ball.y) if world is not None else None
                if opp is not None:
                    side = -1.0 if world.opponents[opp[0]].y > 0 else 1.0
                clear_target = (ball.x + 4.0, side * (f.width / 2 - 1.0))
                self.finish_ball(world, clear_target, KICK_POWER_BACKFIELD, "gk:clear")
                return
            if pred is not None and pred.valid and pred.rolling_towards_own_goal and pred.time_to_own_goal_line < GK_INTERCEPT_MAX_T:
                self._gk_intercepting = True
                y_hit = clamp(pred.y_at_own_goal_line, -(f.goal_width / 2 - 0.15), f.goal_width / 2 - 0.15)
                target = (line_x, y_hit)
                self.action = "gk:intercept"
                debugdraw.point(target[0], target[1], rgb=(1.0, 0.0, 0.0), scale=0.2, ns="gk_intercept")
                self.release_kick()
                self.walk_to(target, face=face, arrive_dist=0.1)
                return
            self._gk_intercepting = False
            dx, dy = ball.x - gx, ball.y - gy
            y_on_line = gy + dy * (GK_LINE_OFFSET_M / dx) if dx > 1e-3 else clamp(ball.y, -f.goal_width / 2, f.goal_width / 2)
            y_on_line = clamp(y_on_line, -GK_MAX_LATERAL_M, GK_MAX_LATERAL_M)
            out = clamp((ball.x - gx) * GK_COME_OUT_GAIN, 0.0, GK_COME_OUT_MAX_M)
            target = (line_x + out, y_on_line)
            self.action = "gk:line"

        debugdraw.point(target[0], target[1], rgb=(0.0, 0.6, 1.0), scale=0.2, ns="gk_target")
        self.release_kick()
        self.walk_to(target, face=face, avoid_ball=True, avoid_robots=True)

    # ------------------------------------------------------------------ positioning
    def go_to_anchor(self, target: Optional[tuple[float, float]], label: str) -> None:
        """Walk to a coordination anchor facing the ball (supporters, defenders, wings)."""
        if target is None or self.pose is None:
            self.action = f"{label}:stop"
            self.stop()
            return
        tx, ty = self._clamp_in_field(target[0], target[1], 0.5)
        self.action = label
        debugdraw.point(tx, ty, rgb=(0.3, 1.0, 0.3), scale=0.18, ns=f"anchor_{label}")
        self.move_to_position((tx, ty))

    def keep_distance_from_ball(self, min_dist: float) -> None:
        """Opponent restart rule: stay at least `min_dist` from the ball, between ball and our goal."""
        ctx = self.context
        ball = ctx.ball if ctx is not None else None
        if ctx is None or ball is None or self.pose is None:
            self.stop()
            return
        gx, gy = own_goal(ctx)
        dx, dy = gx - ball.x, gy - ball.y
        d = math.hypot(dx, dy)
        ux, uy = (dx / d, dy / d) if d > 1e-6 else (-1.0, 0.0)
        tx, ty = self._clamp_in_field(ball.x + ux * (min_dist + 0.2), ball.y + uy * (min_dist + 0.2))
        self.action = "keep_distance"
        self.move_to_position((tx, ty))
