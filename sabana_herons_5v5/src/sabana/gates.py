"""Stateful shoot / pass gates (PPOSkillGate.cpp pattern, deterministic decision).

Each gate has stricter ENTER than HOLD conditions plus an arm-frame count, so a
marginal situation cannot flip shoot/pass/dribble on consecutive frames. Distances
are Booster K1 scale on the 14 x 9 m field (the SPL values in Sabana are ~3x smaller).

Decision priority: shoot > pass > clear / dribble.
v2: when neither gate is armed and the ball is behind `clear_max_x` (our half), the skill is
"clear" (a stronger kick towards the opponent goal) instead of a soft "dribble" (heron.md 9.1).
`clear_max_x=None` keeps the v1 behaviour.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class Decision:
    shoot_armed: bool = False
    pass_armed: bool = False
    pass_target_id: Optional[int] = None
    pass_target: Optional[tuple[float, float]] = None
    shot_opening: float = 0.0      # 0..1 lateral clearance of the best shot line (normalised)
    ball_fresh: bool = False
    skill: str = "dribble"         # "shoot" | "pass" | "clear" | "dribble"


class SkillGates:
    def __init__(
        self,
        fresh_max_age: float = 0.6,
        shoot_goal_enter: float = 6.5, shoot_goal_hold: float = 7.5,
        shoot_open_enter: float = 0.30, shoot_open_hold: float = 0.20,
        shoot_arm_frames: int = 3,
        pass_min_dist: float = 2.0, pass_max_dist: float = 6.5,
        pass_lane_enter: float = 0.9, pass_lane_hold: float = 0.6,
        pass_ahead_min: float = 0.5,
        pass_opp_near_enter: float = 1.6, pass_opp_near_hold: float = 1.2,
        pass_arm_frames: int = 2,
        opening_norm: float = 1.0,
        clear_max_x: Optional[float] = None,
    ) -> None:
        self.p = dict(locals())
        self.p.pop("self")
        self.shoot_armed = False
        self.pass_armed = False
        self.shoot_streak = 0
        self.pass_streak = 0
        self.pass_target_id: Optional[int] = None

    def reset(self) -> None:
        self.shoot_armed = self.pass_armed = False
        self.shoot_streak = self.pass_streak = 0
        self.pass_target_id = None

    # ------------------------------------------------------------------ features
    @staticmethod
    def shot_opening(ctx, samples: int = 7, post_margin: float = 0.35, norm: float = 1.0) -> tuple[float, tuple[float, float]]:
        """Best goal sample by lateral clearance of the ball->target line. Returns (opening 0..1, target)."""
        ball = ctx.ball
        f = ctx.field
        gx = f.length / 2.0 + 0.25
        half = f.goal_width / 2.0 - post_margin
        best_open, best_t = -1.0, (gx, 0.0)
        for i in range(max(3, samples)):
            ty = -half + 2 * half * i / (samples - 1)
            clear = 3.0
            for r in ctx.opponents.values():
                if r.pose is None:
                    continue
                c = _lane_clearance(ball.x, ball.y, gx, ty, r.pose.x, r.pose.y)
                clear = min(clear, c)
            opening = min(1.0, clear / norm)
            opening -= 0.03 * abs(ty) / max(half, 1e-6)
            if opening > best_open:
                best_open, best_t = opening, (gx, ty)
        return max(0.0, best_open), best_t

    # ------------------------------------------------------------------ step
    def step(self, ctx, world, striker, teammates: List) -> Decision:
        d = Decision()
        ball = ctx.ball
        if ball is None or striker is None or striker.pose is None:
            self.reset()
            return d
        p = self.p
        f = ctx.field
        pred = world.prediction if world is not None else None
        if world is None:
            d.ball_fresh = True                      # no tracker available: trust the raw context
        else:
            # a LOST / invalid track is never fresh, even if the raw context still carries a ball
            d.ball_fresh = pred is not None and pred.valid and pred.age <= p["fresh_max_age"]
        if not d.ball_fresh:
            self.shoot_armed, self.shoot_streak = False, 0
            self.pass_armed, self.pass_streak, self.pass_target_id = False, 0, None

        # ---- shoot gate
        opening, target = self.shot_opening(ctx, norm=p["opening_norm"])
        d.shot_opening = opening
        goal_dist = math.hypot(f.length / 2.0 - ball.x, ball.y)
        enter = d.ball_fresh and goal_dist <= p["shoot_goal_enter"] and opening >= p["shoot_open_enter"]
        hold = d.ball_fresh and goal_dist <= p["shoot_goal_hold"] and opening >= p["shoot_open_hold"]
        if not self.shoot_armed:
            self.shoot_streak = self.shoot_streak + 1 if enter else 0
            if self.shoot_streak >= p["shoot_arm_frames"]:
                self.shoot_armed = True
        elif not hold:
            self.shoot_armed, self.shoot_streak = False, 0
        d.shoot_armed = self.shoot_armed

        # ---- pass gate: a teammate ahead, in a clear lane, not marked
        best_id, best_pos, best_score = None, None, -1.0
        for m in teammates:
            if m is striker or m.pose is None or getattr(m, "role", "") == "gk":
                continue
            dist_m = math.hypot(m.pose.x - ball.x, m.pose.y - ball.y)
            ahead = m.pose.x - ball.x
            if dist_m < p["pass_min_dist"] or dist_m > p["pass_max_dist"] or ahead < p["pass_ahead_min"]:
                continue
            lane = 5.0
            marked = 5.0
            for r in ctx.opponents.values():
                if r.pose is None:
                    continue
                lane = min(lane, _lane_clearance(ball.x, ball.y, m.pose.x, m.pose.y, r.pose.x, r.pose.y))
                marked = min(marked, math.hypot(r.pose.x - m.pose.x, r.pose.y - m.pose.y))
            holding = self.pass_armed and self.pass_target_id == m.id
            lane_ok = lane >= (p["pass_lane_hold"] if holding else p["pass_lane_enter"])
            mark_ok = marked >= (p["pass_opp_near_hold"] if holding else p["pass_opp_near_enter"])
            if lane_ok and mark_ok:
                score = ahead + 0.5 * lane + 0.3 * marked
                if score > best_score:
                    best_score, best_id, best_pos = score, m.id, (m.pose.x, m.pose.y)
        pass_enter = d.ball_fresh and best_id is not None
        if not self.pass_armed:
            self.pass_streak = self.pass_streak + 1 if pass_enter else 0
            if self.pass_streak >= p["pass_arm_frames"]:
                self.pass_armed, self.pass_target_id = True, best_id
        elif not pass_enter:
            self.pass_armed, self.pass_streak, self.pass_target_id = False, 0, None
        else:
            self.pass_target_id = best_id
        d.pass_armed = self.pass_armed
        d.pass_target_id = self.pass_target_id if self.pass_armed else None
        d.pass_target = best_pos if self.pass_armed else None

        # ---- decision (shoot > pass > dribble). Passing is only preferred when the shot is poor.
        if d.shoot_armed and (opening >= 0.45 or not d.pass_armed):
            d.skill = "shoot"
        elif d.pass_armed and d.pass_target is not None:
            d.skill = "pass"
        elif d.shoot_armed:
            d.skill = "shoot"
        elif p["clear_max_x"] is not None and ball.x < p["clear_max_x"]:
            d.skill = "clear"
        else:
            d.skill = "dribble"
        return d


def _lane_clearance(ax, ay, bx, by, px, py) -> float:
    dx, dy = bx - ax, by - ay
    seg = math.hypot(dx, dy)
    if seg < 1e-6:
        return math.hypot(px - ax, py - ay)
    ux, uy = dx / seg, dy / seg
    along = (px - ax) * ux + (py - ay) * uy
    if along <= 0.0 or along >= seg:
        return math.inf
    return abs(-(px - ax) * uy + (py - ay) * ux)
