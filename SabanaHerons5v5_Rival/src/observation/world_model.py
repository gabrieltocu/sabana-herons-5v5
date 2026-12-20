"""World model: turns the per-frame Context into tracked, time-aware state.

The simulator gives ground-truth positions but no velocities. Velocity is what a
goalkeeper needs to intercept and what a striker needs to lead a rolling ball.
Everything here is derived with the Observation v2 rules (capture timestamps,
validity flags, no spikes on dropouts).

Frame: team-relative field frame of Context (+x towards the opponent goal, m).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional

from .kinematics import BallTracker, EntityTrack, KinematicState, Measurement, TrackConfig, TrackStatus


@dataclass(frozen=True)
class BallPrediction:
    """Prediction derived from the ball track (all fields valid only if `valid`)."""

    valid: bool
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    speed: float = 0.0
    status: TrackStatus = TrackStatus.LOST
    age: float = 0.0
    rolling_towards_own_goal: bool = False
    time_to_own_goal_line: float = math.inf   # s until x reaches own goal line, inf if never
    y_at_own_goal_line: float = 0.0          # predicted y where it crosses our goal line
    stop_x: float = 0.0                      # where the ball will stop (friction model)
    stop_y: float = 0.0

    def position_at(self, t: float, decel: float) -> tuple[float, float]:
        """Ball position after t seconds with constant deceleration along velocity."""
        return _advance(self.x, self.y, self.vx, self.vy, t, decel)


def _advance(x: float, y: float, vx: float, vy: float, t: float, decel: float) -> tuple[float, float]:
    speed = math.hypot(vx, vy)
    if speed < 1e-6 or t <= 0.0:
        return x, y
    t_stop = speed / decel if decel > 0 else math.inf
    t = min(t, t_stop)
    dist = speed * t - 0.5 * decel * t * t
    ux, uy = vx / speed, vy / speed
    return x + ux * dist, y + uy * dist


class WorldModel:
    """Ball + opponent trackers fed from Context at the control rate."""

    def __init__(
        self,
        track_cfg: Optional[TrackConfig] = None,
        ball_decel: float = 0.6,
        min_rolling_speed: float = 0.25,
        own_goal_x: float = -7.0,
        goal_half_width: float = 1.3,
    ) -> None:
        self.cfg = track_cfg or TrackConfig(max_dt=0.25, timeout=1.5, max_speed=8.0, ema_alpha_v=0.35, ema_alpha_a=0.2)
        self.ball_decel = ball_decel
        self.min_rolling_speed = min_rolling_speed
        self.own_goal_x = own_goal_x
        self.goal_half_width = goal_half_width
        self._ball = BallTracker(self.cfg)
        self._opponents: Dict[int, EntityTrack] = {}
        self._last_ball_stamp: Optional[float] = None
        self._last_opp_stamp: Dict[int, float] = {}
        self.ball: KinematicState = KinematicState(0, TrackStatus.LOST, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, False, False)
        self.opponents: Dict[int, KinematicState] = {}
        self.prediction = BallPrediction(valid=False)

    # ------------------------------------------------------------------ update
    def update(self, ctx) -> None:
        """Feed the current Context. Call once per play() frame."""
        now = float(ctx.now)
        field = getattr(ctx, "field", None)
        if field is not None:
            self.own_goal_x = -field.length / 2.0
            self.goal_half_width = field.goal_width / 2.0

        ball = getattr(ctx, "ball", None)
        if ball is not None and ball.last_seen_at != self._last_ball_stamp:
            m = Measurement(t=float(ball.last_seen_at), x=float(ball.x), y=float(ball.y),
                            detector_confidence=float(getattr(ball, "confidence", 1.0)))
            self.ball = self._ball.step(m.t, m)
            self._last_ball_stamp = ball.last_seen_at
        else:
            self.ball = self._ball.step(now, None)

        opps = getattr(ctx, "opponents", {}) or {}
        for pid, r in opps.items():
            tr = self._opponents.get(pid)
            if tr is None:
                tr = EntityTrack(pid, self.cfg)
                self._opponents[pid] = tr
            pose = getattr(r, "pose", None)
            stamp = float(getattr(r, "last_seen_at", 0.0))
            if pose is not None and stamp != self._last_opp_stamp.get(pid):
                self.opponents[pid] = tr.update(Measurement(t=stamp, x=float(pose.x), y=float(pose.y)))
                self._last_opp_stamp[pid] = stamp
            else:
                self.opponents[pid] = tr.predict(now)

        self.prediction = self._predict()

    # ------------------------------------------------------------------ queries
    def _predict(self) -> BallPrediction:
        b = self.ball
        if b.status == TrackStatus.LOST:
            return BallPrediction(valid=False)
        vx, vy = (b.vx, b.vy) if b.vel_valid else (0.0, 0.0)
        speed = math.hypot(vx, vy)
        stop_x, stop_y = _advance(b.x, b.y, vx, vy, math.inf, self.ball_decel)
        rolling_own = False
        t_line = math.inf
        y_line = b.y
        if speed >= self.min_rolling_speed and vx < 0.0:
            # distance to our goal line along x, with friction along the velocity
            ux = vx / speed
            dist_x = b.x - self.own_goal_x
            # path length needed so that the x component covers dist_x
            needed = dist_x / max(1e-6, -ux)
            # solve speed*t - 0.5*a*t^2 = needed
            a = self.ball_decel
            disc = speed * speed - 2.0 * a * needed
            if disc >= 0.0:
                t_line = (speed - math.sqrt(disc)) / a if a > 0 else needed / speed
                px, py = _advance(b.x, b.y, vx, vy, t_line, a)
                y_line = py
                rolling_own = abs(y_line) <= self.goal_half_width + 0.4
        return BallPrediction(
            valid=True, x=b.x, y=b.y, vx=vx, vy=vy, speed=speed, status=b.status, age=b.age,
            rolling_towards_own_goal=rolling_own, time_to_own_goal_line=t_line,
            y_at_own_goal_line=y_line, stop_x=stop_x, stop_y=stop_y,
        )

    def ball_position_at(self, t: float) -> Optional[tuple[float, float]]:
        p = self.prediction
        if not p.valid:
            return None
        return p.position_at(t, self.ball_decel)

    def opponent_speed(self, pid: int) -> float:
        st = self.opponents.get(pid)
        return st.speed if st is not None and st.vel_valid else 0.0

    def nearest_opponent(self, x: float, y: float) -> Optional[tuple[int, float]]:
        best = None
        for pid, st in self.opponents.items():
            if st.status == TrackStatus.LOST:
                continue
            d = math.hypot(st.x - x, st.y - y)
            if best is None or d < best[1]:
                best = (pid, d)
        return best

    def reset(self) -> None:
        self._ball = BallTracker(self.cfg)
        self._opponents.clear()
        self._last_ball_stamp = None
        self._last_opp_stamp.clear()
        self.opponents = {}
        self.prediction = BallPrediction(valid=False)
