"""Role coordinator with hysteresis and EMA coordination targets (Sabana Herons style).

Election rules (per frame, all in team-relative field coordinates, metres):
- goalkeeper: GameController goalkeeper number, else GK_PLAYER_ID, else nearest to our goal.
- striker: lowest cost to the predicted ball. A new candidate must beat the current
  striker by more than `min_gap` for `hysteresis_frames` consecutive frames.
- the remaining field players are ordered by distance to the ball and get
  open_support, off_ball_support, defender, wing (as many as exist).
- defense phase (ball.x < defense_enter_x, leaves when ball.x > defense_exit_x): the
  off_ball_support becomes a second defender.

Targets are smoothed with an EMA so robots do not chase a jittering anchor:
- open lane: ahead of the ball on the side with more clearance from opponents.
- triangle: behind and beside the ball, opposite side of the open support.
- defender: corridor in front of our goal mirroring the ball laterally (from
  PPOActionDecoder::defenderGuardTarget, scaled to the 14 x 9 m field).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional


@dataclass
class Assignment:
    gk_id: Optional[int] = None
    striker_id: Optional[int] = None
    roles: Dict[int, str] = field(default_factory=dict)          # pid -> role
    targets: Dict[int, tuple[float, float]] = field(default_factory=dict)  # pid -> anchor
    defense_phase: bool = False


class _Ema:
    def __init__(self, alpha: float):
        self.alpha = alpha
        self.v: Optional[tuple[float, float]] = None

    def update(self, target: tuple[float, float]) -> tuple[float, float]:
        if self.v is None:
            self.v = target
        else:
            a = self.alpha
            self.v = (a * target[0] + (1 - a) * self.v[0], a * target[1] + (1 - a) * self.v[1])
        return self.v

    def reset(self) -> None:
        self.v = None


class RoleCoordinator:
    def __init__(
        self,
        gk_player_id: int = 1,
        hysteresis_frames: int = 7,
        min_gap: float = 0.2,
        ema_alpha_open_lane: float = 0.15,
        ema_alpha_triangle: float = 0.10,
        defense_enter_x: float = -0.3,
        defense_exit_x: float = 0.3,
        open_ahead: float = 2.0,
        open_lateral: float = 2.5,
        triangle_behind: float = 2.5,
        triangle_lateral: float = 1.8,
        fallen_cost: float = 10.0,
    ) -> None:
        self.gk_player_id = gk_player_id
        self.hysteresis_frames = hysteresis_frames
        self.min_gap = min_gap
        self.defense_enter_x = defense_enter_x
        self.defense_exit_x = defense_exit_x
        self.open_ahead = open_ahead
        self.open_lateral = open_lateral
        self.triangle_behind = triangle_behind
        self.triangle_lateral = triangle_lateral
        self.fallen_cost = fallen_cost
        self._open = _Ema(ema_alpha_open_lane)
        self._tri = _Ema(ema_alpha_triangle)
        self._striker_id: Optional[int] = None
        self._candidate_id: Optional[int] = None
        self._candidate_streak = 0
        self._defense = False
        # supporter role order stickiness (same hysteresis_frames as the striker election)
        self._rest_order: List[int] = []
        self._rest_ids: set = set()
        self._rest_streak = 0
        self.assignment = Assignment()

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _dist(ax, ay, bx, by) -> float:
        return math.hypot(ax - bx, ay - by)

    def _ball_cost(self, ctx, world, p, lead_speed: float, lead_max_t: float, lead_min_ball_speed: float) -> float:
        ball = ctx.ball
        if ball is None or p.pose is None:
            return math.inf
        bx, by = ball.x, ball.y
        pred = world.prediction if world is not None else None
        if pred is not None and pred.valid and pred.speed >= lead_min_ball_speed:
            t = min(lead_max_t, self._dist(p.pose.x, p.pose.y, bx, by) / max(0.3, lead_speed))
            bx, by = world.ball_position_at(t) or (bx, by)
        cost = self._dist(p.pose.x, p.pose.y, bx, by)
        if getattr(p, "is_fallen", False):
            cost += self.fallen_cost
        return cost

    def _goalkeeper_id(self, ctx, players) -> Optional[int]:
        gk = None
        g = ctx.game
        if g is not None:
            team = g.get_team_state(ctx.team_id)
            if team is not None and team.goalkeeper > 0:
                gk = int(team.goalkeeper)
        if gk is None:
            gk = self.gk_player_id
        ids = {p.id for p in players}
        if gk in ids:
            return gk
        if not players:
            return None
        gx = -ctx.field.length / 2.0
        return min(players, key=lambda p: self._dist(p.pose.x, p.pose.y, gx, 0.0)).id

    # ------------------------------------------------------------------ main
    def update(self, ctx, world, players: List, *, lead_speed=1.2, lead_max_t=1.2, lead_min_ball_speed=0.3) -> Assignment:
        a = Assignment()
        if not players:
            self.assignment = a
            return a
        f = ctx.field
        ball = ctx.ball

        a.gk_id = self._goalkeeper_id(ctx, players)
        fieldp = [p for p in players if p.id != a.gk_id]

        # --- striker election with frame hysteresis
        if fieldp and ball is not None:
            costs = {p.id: self._ball_cost(ctx, world, p, lead_speed, lead_max_t, lead_min_ball_speed) for p in fieldp}
            best_id = min(costs, key=costs.get)
            cur = self._striker_id if self._striker_id in costs else None
            if cur is None:
                self._striker_id = best_id
                self._candidate_id, self._candidate_streak = None, 0
            elif best_id != cur and costs[best_id] + self.min_gap < costs[cur]:
                if self._candidate_id == best_id:
                    self._candidate_streak += 1
                else:
                    self._candidate_id, self._candidate_streak = best_id, 1
                if self._candidate_streak >= self.hysteresis_frames:
                    self._striker_id = best_id
                    self._candidate_id, self._candidate_streak = None, 0
            else:
                self._candidate_id, self._candidate_streak = None, 0
        elif fieldp:
            self._striker_id = fieldp[0].id
        else:
            self._striker_id = None
        a.striker_id = self._striker_id

        # --- defense phase hysteresis
        if ball is not None:
            if not self._defense and ball.x < self.defense_enter_x:
                self._defense = True
            elif self._defense and ball.x > self.defense_exit_x:
                self._defense = False
        a.defense_phase = self._defense

        # --- remaining roles by distance to ball
        rest = [p for p in fieldp if p.id != a.striker_id]
        if ball is not None:
            rest.sort(key=lambda p: self._dist(p.pose.x, p.pose.y, ball.x, ball.y))
        desired = [p.id for p in rest]
        if self._rest_ids == set(desired) and self._rest_order and self._rest_order != desired:
            # a different ordering must persist hysteresis_frames before roles are swapped
            self._rest_streak += 1
            if self._rest_streak >= self.hysteresis_frames:
                self._rest_order, self._rest_streak = desired, 0
            else:
                desired = self._rest_order
        else:
            self._rest_order, self._rest_ids, self._rest_streak = desired, set(desired), 0
        order = ["open_support", "off_ball_support", "defender", "wing"]
        for i, pid in enumerate(desired):
            a.roles[pid] = order[i] if i < len(order) else "wing"
        if self._defense:
            for pid, r in a.roles.items():
                if r == "off_ball_support":
                    a.roles[pid] = "defender"
        for p in players:
            if p.id == a.gk_id:
                a.roles[p.id] = "gk"
            elif p.id == a.striker_id:
                a.roles[p.id] = "striker"

        # --- coordination targets
        if ball is not None:
            half_l, half_w = f.length / 2.0, f.width / 2.0
            striker = next((p for p in players if p.id == a.striker_id), None)
            open_raw = self._open_lane_target(ctx, world, ball, half_l, half_w)
            open_t = self._open.update(open_raw)
            side = 1.0 if open_t[1] >= 0 else -1.0
            tri_raw = (
                max(-half_l + f.penalty_area_length, ball.x - self.triangle_behind),
                _clamp(-side * self.triangle_lateral + ball.y * 0.3, -half_w + 0.6, half_w - 0.6),
            )
            tri_t = self._tri.update(tri_raw)
            defenders = 0
            for pid, r in a.roles.items():
                if r == "open_support":
                    a.targets[pid] = open_t
                elif r == "off_ball_support":
                    a.targets[pid] = tri_t
                elif r == "defender":
                    a.targets[pid] = self._defender_target(ctx, ball, defenders)
                    defenders += 1
                elif r == "wing":
                    a.targets[pid] = (_clamp(ball.x + 1.0, -half_l + 2.0, half_l - 2.5), -side * (half_w - 1.5))
            _ = striker
        else:
            self._open.reset()
            self._tri.reset()
        self.assignment = a
        return a

    def _open_lane_target(self, ctx, world, ball, half_l, half_w) -> tuple[float, float]:
        """Ahead of the ball, on the side with the largest clearance from opponents."""
        x = _clamp(ball.x + self.open_ahead, -half_l + 2.0, half_l - ctx.field.goal_area_length - 0.6)
        best, best_clear = (x, self.open_lateral), -1.0
        for ty in (self.open_lateral, -self.open_lateral, self.open_lateral * 0.6, -self.open_lateral * 0.6):
            y = _clamp(ball.y + ty, -half_w + 0.6, half_w - 0.6)
            clear = 10.0
            for r in ctx.opponents.values():
                if r.pose is None:
                    continue
                clear = min(clear, math.hypot(r.pose.x - x, r.pose.y - y))
                # penalise opponents standing in the pass lane ball -> (x, y)
                clear = min(clear, _lane_clearance(ball.x, ball.y, x, y, r.pose.x, r.pose.y) + 0.5)
            if clear > best_clear:
                best_clear, best = clear, (x, y)
        return best

    def _defender_target(self, ctx, ball, index: int) -> tuple[float, float]:
        """Corridor in front of our goal, mirroring the ball laterally (Sabana defender anchor)."""
        f = ctx.field
        own_goal_x = -f.length / 2.0
        min_x = own_goal_x + f.goal_area_length + 0.6     # ~ -5.4
        max_x = own_goal_x + f.penalty_area_length + 3.0  # ~ -1.0
        threat = _clamp((max_x - ball.x) / (max_x - own_goal_x), 0.0, 1.0)
        x = min_x + (max_x - min_x) * (1.0 - threat)
        if ball.x > 1.0:
            x = -2.5
        y = _clamp(ball.y * 0.65, -(f.width / 2 - 1.2), f.width / 2 - 1.2)
        if index > 0:
            y = _clamp(y - math.copysign(1.6, y if abs(y) > 1e-3 else 1.0), -(f.width / 2 - 1.2), f.width / 2 - 1.2)
            x -= 0.8
        return (x, y)


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _lane_clearance(ax, ay, bx, by, px, py) -> float:
    """Perpendicular distance from point p to segment a->b (inf if p is not beside the segment)."""
    dx, dy = bx - ax, by - ay
    seg = math.hypot(dx, dy)
    if seg < 1e-6:
        return math.hypot(px - ax, py - ay)
    ux, uy = dx / seg, dy / seg
    along = (px - ax) * ux + (py - ay) * uy
    if along <= 0.0 or along >= seg:
        return math.inf
    return abs(-(px - ax) * uy + (py - ay) * ux)
