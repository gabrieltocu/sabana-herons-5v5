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
        online_calibration: bool = False,
        decel_bounds: tuple[float, float] = (0.1, 3.0),
        robot_speed: float = 1.2,
        robot_speed_bounds: tuple[float, float] = (0.3, 2.5),
    ) -> None:
        self.cfg = track_cfg or TrackConfig(max_dt=0.25, timeout=1.5, max_speed=8.0, ema_alpha_v=0.35, ema_alpha_a=0.2)
        self.ball_decel = ball_decel
        # v2: online calibration of rolling friction and robot walking speed (heron.md 9.7)
        self.online_calibration = online_calibration
        self.decel_bounds = decel_bounds
        self.robot_speed = robot_speed
        self.robot_speed_bounds = robot_speed_bounds
        self.decel_samples = 0
        self._roll: list[tuple[float, float]] = []            # (t, speed) of the current free-roll segment
        self._mate_last: Dict[int, tuple[float, float, float]] = {}   # pid -> (t, x, y)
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

        if self.online_calibration:
            self._calibrate(ctx, now)
        self.prediction = self._predict()

    # ------------------------------------------------------------------ online calibration (v2)
    def _calibrate(self, ctx, now: float) -> None:
        """Estimate rolling deceleration and robot walking speed from the observed data.

        Deceleration: while the ball rolls freely (measured track, speed 0.3-6 m/s, no robot within
        0.8 m), (t, speed) pairs are collected; once a segment spans >= 0.6 s, the slope of a
        least-squares line through them is one sample of -decel. Samples are blended with an EMA
        (alpha 0.25) and clamped to `decel_bounds`. Any contact, stop or tracking gap ends the
        segment, so kicks and collisions never enter the estimate.

        Robot speed: per-teammate finite differences over >= 0.2 s; speeds above 0.3 m/s (i.e. while
        walking) are blended with a slow EMA (alpha 0.02) into `robot_speed`.
        """
        b = self.ball
        free = False
        if b.status == TrackStatus.MEASURED and b.vel_valid:
            # raw finite difference: the simulator gives exact positions, and the EMA lag would bias the slope
            speed = math.hypot(b.vx_raw, b.vy_raw) if (b.vx_raw or b.vy_raw) else math.hypot(b.vx, b.vy)
            near = False
            for robots in (getattr(ctx, "teammates", {}) or {}, getattr(ctx, "opponents", {}) or {}):
                for r in robots.values():
                    pose = getattr(r, "pose", None)
                    if pose is not None and math.hypot(pose.x - b.x, pose.y - b.y) < 0.8:
                        near = True
                        break
                if near:
                    break
            free = 0.3 <= speed <= 6.0 and not near
            if free:
                if self._roll and b.t_capture - self._roll[-1][0] > 0.2:
                    self._roll = []                           # tracking gap: start a new segment
                if not self._roll or b.t_capture > self._roll[-1][0]:
                    self._roll.append((b.t_capture, speed))
        if not free:
            self._roll = []
        if len(self._roll) >= 10 and self._roll[-1][0] - self._roll[0][0] >= 0.6:
            n = len(self._roll)
            mt = sum(t for t, _ in self._roll) / n
            ms = sum(s for _, s in self._roll) / n
            var = sum((t - mt) ** 2 for t, _ in self._roll)
            if var > 1e-9:
                slope = sum((t - mt) * (s - ms) for t, s in self._roll) / var
                decel = -slope
                lo, hi = self.decel_bounds
                if 0.02 < decel < 2 * hi:
                    a = 0.25 if self.decel_samples else 1.0
                    self.ball_decel = min(hi, max(lo, (1 - a) * self.ball_decel + a * decel))
                    self.decel_samples += 1
            self._roll = []

        for pid, r in (getattr(ctx, "teammates", {}) or {}).items():
            pose = getattr(r, "pose", None)
            if pose is None:
                continue
            last = self._mate_last.get(pid)
            if last is None or now - last[0] > 1.0:
                self._mate_last[pid] = (now, pose.x, pose.y)
                continue
            dt = now - last[0]
            if dt >= 0.2:
                v = math.hypot(pose.x - last[1], pose.y - last[2]) / dt
                if 0.3 < v < 3.0:
                    lo, hi = self.robot_speed_bounds
                    self.robot_speed = min(hi, max(lo, 0.98 * self.robot_speed + 0.02 * v))
                self._mate_last[pid] = (now, pose.x, pose.y)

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
