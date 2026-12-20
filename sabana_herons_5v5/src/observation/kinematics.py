"""
Reference implementation (Python, framework-free) of the temporal layer proposed
for Booster Observation v2: per-entity tracks with capture-timestamped position,
derived velocity/acceleration, explicit validity flags, measurement age and
status (measured / predicted / lost).

This file is a *specification by example*: the C++ port for `src/brain` must
reproduce the same decisions (dt guards, chain reset, EMA filters, timeout).
All units are SI (metres, seconds). The frame is whatever the caller feeds in;
position, velocity and acceleration are always expressed in that same frame.

Rules implemented (see 00_INFORME_OBSERVATION_V2.md, section 9):
  * v_t = (p_t - p_{t-1}) / (t_t - t_{t-1}); a_t = (v_t - v_{t-1}) / (t_t - t_{t-1})
  * dt <= min_dt is rejected (duplicate or non-monotonic capture timestamps)
  * dt >  max_dt breaks the derivative chain: position is accepted, velocity and
    acceleration become invalid until enough consecutive samples exist again
  * velocities above max_speed are treated as association failures, not as data
  * acceleration is only derived from two consecutive *valid* velocities
  * an EMA filter is applied to v and a; the raw value is kept for diagnostics
  * without measurements the track coasts (status PREDICTED) with growing age;
    after `timeout` seconds it is LOST and its state is reset
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple


class TrackStatus(str, Enum):
    MEASURED = "measured"
    PREDICTED = "predicted"
    OCCLUDED = "occluded"  # caller-provided: detector saw a partial box / depth hole
    LOST = "lost"


class RejectReason(str, Enum):
    NONE = "none"
    DT_NON_POSITIVE = "dt_non_positive"
    DT_TOO_LARGE = "dt_too_large"
    SPEED_OUTLIER = "speed_outlier"
    ACCEL_OUTLIER = "accel_outlier"
    NOT_FINITE = "not_finite"


@dataclass
class Measurement:
    """One associated detection for an entity, already expressed in the target frame."""

    t: float  # capture timestamp (seconds). Never the arrival time.
    x: float
    y: float
    z: float = 0.0
    detector_confidence: float = 1.0  # 0..1
    depth_quality: float = 0.0  # 0..1, 0 when no depth was used
    depth_samples: int = 0
    occluded: bool = False


@dataclass
class TrackConfig:
    min_dt: float = 1e-3  # s; reject dt <= min_dt
    max_dt: float = 0.25  # s; chain reset above this gap
    timeout: float = 2.0  # s; PREDICTED -> LOST
    max_speed: float = 8.0  # m/s; above this the association is rejected
    max_accel: float = 40.0  # m/s^2; above this the acceleration sample is dropped
    ema_alpha_v: float = 0.5  # 1.0 = no filtering
    ema_alpha_a: float = 0.3
    min_vel_samples: int = 2  # positions needed before velocity is valid
    min_acc_samples: int = 2  # valid velocities needed before acceleration is valid
    predict_with_velocity: bool = True


@dataclass
class KinematicState:
    track_id: int
    status: TrackStatus
    t_capture: float  # timestamp of the last accepted measurement
    t_state: float  # timestamp this state refers to (== t_capture when MEASURED)
    age: float  # t_state - t_capture
    x: float
    y: float
    z: float
    vx: float
    vy: float
    ax: float
    ay: float
    vel_valid: bool
    acc_valid: bool
    derived: bool = True  # velocity/acceleration are derived, never measured
    hits: int = 0
    reject_reason: RejectReason = RejectReason.NONE
    detector_confidence: float = 0.0
    depth_quality: float = 0.0
    depth_samples: int = 0
    vx_raw: float = 0.0
    vy_raw: float = 0.0

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


def _finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


class EntityTrack:
    """Temporal state of one entity (ball, one opponent, one teammate)."""

    def __init__(self, track_id: int, cfg: TrackConfig):
        self.track_id = track_id
        self.cfg = cfg
        self.reset_all()

    # ------------------------------------------------------------------ state
    def reset_all(self) -> None:
        self.last: Optional[Measurement] = None
        self.hits = 0
        self.status = TrackStatus.LOST
        self._reset_chain()

    def _reset_chain(self) -> None:
        """Forget derivatives but keep the last position."""
        self.pos_samples = 1 if self.last is not None else 0
        self.vel_samples = 0
        self.vx = self.vy = 0.0
        self.ax = self.ay = 0.0
        self.vx_raw = self.vy_raw = 0.0
        self.prev_vx: Optional[float] = None
        self.prev_vy: Optional[float] = None
        self.prev_v_t: Optional[float] = None
        self.vel_valid = False
        self.acc_valid = False

    # ------------------------------------------------------------- interface
    def update(self, m: Measurement) -> KinematicState:
        reason = RejectReason.NONE
        if not _finite(m.t, m.x, m.y, m.z):
            return self._state(self.last.t if self.last else m.t, RejectReason.NOT_FINITE)

        if self.last is None:
            self._accept(m)
            return self._state(m.t, reason)

        dt = m.t - self.last.t
        if dt <= self.cfg.min_dt:
            # Duplicate / out-of-order capture timestamp: the sample is ignored
            # entirely. Silent acceptance would create infinite velocities.
            return self._state(self.last.t, RejectReason.DT_NON_POSITIVE)

        if dt > self.cfg.max_dt:
            # Temporal gap too large: the position is trusted, the derivative
            # chain is not. This is what prevents spikes when a detection is
            # recovered after a dropout.
            self._reset_chain()
            self._accept(m)
            return self._state(m.t, RejectReason.DT_TOO_LARGE)

        vx_raw = (m.x - self.last.x) / dt
        vy_raw = (m.y - self.last.y) / dt
        if math.hypot(vx_raw, vy_raw) > self.cfg.max_speed:
            # Physically impossible jump: most likely a wrong association or an
            # outlier depth. Reject the sample; do not touch the state.
            return self._state(self.last.t, RejectReason.SPEED_OUTLIER)

        # --- velocity (EMA on the finite-difference estimate)
        self.vx_raw, self.vy_raw = vx_raw, vy_raw
        if self.vel_samples == 0:
            self.vx, self.vy = vx_raw, vy_raw
        else:
            a = self.cfg.ema_alpha_v
            self.vx = a * vx_raw + (1 - a) * self.vx
            self.vy = a * vy_raw + (1 - a) * self.vy
        self.vel_samples += 1
        self.pos_samples += 1
        self.vel_valid = self.pos_samples >= self.cfg.min_vel_samples

        # --- acceleration from two consecutive valid velocities
        if self.prev_vx is not None and self.prev_v_t is not None and self.vel_valid:
            dtv = m.t - self.prev_v_t
            if dtv > self.cfg.min_dt:
                ax_raw = (self.vx - self.prev_vx) / dtv
                ay_raw = (self.vy - self.prev_vy) / dtv
                if math.hypot(ax_raw, ay_raw) <= self.cfg.max_accel:
                    if not self.acc_valid:
                        self.ax, self.ay = ax_raw, ay_raw
                    else:
                        b = self.cfg.ema_alpha_a
                        self.ax = b * ax_raw + (1 - b) * self.ax
                        self.ay = b * ay_raw + (1 - b) * self.ay
                    self.acc_valid = self.vel_samples >= self.cfg.min_acc_samples
                else:
                    reason = RejectReason.ACCEL_OUTLIER
        if self.vel_valid:
            self.prev_vx, self.prev_vy, self.prev_v_t = self.vx, self.vy, m.t

        self._accept(m)
        return self._state(m.t, reason)

    def predict(self, t_now: float) -> KinematicState:
        """State without a new measurement at time t_now (coasting)."""
        if self.last is None:
            return self._state(t_now, RejectReason.NONE)
        age = t_now - self.last.t
        if age > self.cfg.timeout:
            self.status = TrackStatus.LOST
            st = self._state(t_now, RejectReason.NONE)
            self.reset_all()
            return st
        if age > 0:
            self.status = TrackStatus.PREDICTED
        return self._state(t_now, RejectReason.NONE)

    # -------------------------------------------------------------- helpers
    def _accept(self, m: Measurement) -> None:
        if self.last is None:
            self.pos_samples = 1
        self.last = m
        self.hits += 1
        self.status = TrackStatus.OCCLUDED if m.occluded else TrackStatus.MEASURED

    def _state(self, t_state: float, reason: RejectReason) -> KinematicState:
        if self.last is None:
            return KinematicState(
                self.track_id, TrackStatus.LOST, t_state, t_state, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False, False,
                hits=0, reject_reason=reason,
            )
        age = max(0.0, t_state - self.last.t)
        x, y, z = self.last.x, self.last.y, self.last.z
        if self.status == TrackStatus.PREDICTED and self.vel_valid and self.cfg.predict_with_velocity:
            x += self.vx * age
            y += self.vy * age
        return KinematicState(
            track_id=self.track_id,
            status=self.status,
            t_capture=self.last.t,
            t_state=t_state,
            age=age,
            x=x, y=y, z=z,
            vx=self.vx if self.vel_valid else 0.0,
            vy=self.vy if self.vel_valid else 0.0,
            ax=self.ax if self.acc_valid else 0.0,
            ay=self.ay if self.acc_valid else 0.0,
            vel_valid=self.vel_valid,
            acc_valid=self.acc_valid,
            hits=self.hits,
            reject_reason=reason,
            detector_confidence=self.last.detector_confidence,
            depth_quality=self.last.depth_quality,
            depth_samples=self.last.depth_samples,
            vx_raw=self.vx_raw,
            vy_raw=self.vy_raw,
        )


@dataclass
class AssociationConfig:
    base_gate: float = 0.6  # m; gate radius at dt = 0
    speed_gate: float = 3.0  # m/s; gate grows with elapsed time
    confirm_hits: int = 2  # hits before a track is reported as confirmed
    max_tracks: int = 8


class TrackManager:
    """Nearest-neighbour association with per-track gating for one entity class.

    Intended for opponents/teammates (several simultaneous entities). The ball
    uses a single EntityTrack with the same rules (see BallTracker below).
    """

    def __init__(self, cfg: TrackConfig, assoc: AssociationConfig):
        self.cfg = cfg
        self.assoc = assoc
        self.tracks: Dict[int, EntityTrack] = {}
        self._next_id = 1

    def _new_track(self) -> EntityTrack:
        tr = EntityTrack(self._next_id, self.cfg)
        self.tracks[tr.track_id] = tr
        self._next_id += 1
        return tr

    def step(self, t: float, measurements: Sequence[Measurement]) -> List[KinematicState]:
        # Build candidate pairs (distance to predicted position, gated by age).
        pairs: List[Tuple[float, int, int]] = []
        preds: Dict[int, KinematicState] = {}
        for tid, tr in self.tracks.items():
            preds[tid] = tr.predict(t)
        for tid, p in preds.items():
            if p.status == TrackStatus.LOST:
                continue
            gate = self.assoc.base_gate + self.assoc.speed_gate * p.age
            for j, m in enumerate(measurements):
                d = math.hypot(m.x - p.x, m.y - p.y)
                if d <= gate:
                    pairs.append((d, tid, j))
        pairs.sort()
        used_tracks, used_meas = set(), set()
        states: List[KinematicState] = []
        for d, tid, j in pairs:
            if tid in used_tracks or j in used_meas:
                continue
            used_tracks.add(tid)
            used_meas.add(j)
            states.append(self.tracks[tid].update(measurements[j]))
        # Unassigned measurements start new tracks.
        for j, m in enumerate(measurements):
            if j in used_meas:
                continue
            if len(self.tracks) >= self.assoc.max_tracks:
                break
            tr = self._new_track()
            states.append(tr.update(m))
            used_tracks.add(tr.track_id)
        # Unassigned tracks coast or die. The LOST state is reported exactly once
        # (the consumer must be able to see the transition), then the track is
        # removed so its id is never re-used.
        for tid in list(self.tracks.keys()):
            if tid in used_tracks:
                continue
            st = preds[tid]
            states.append(st)
            if st.status == TrackStatus.LOST:
                del self.tracks[tid]
        return states

    def confirmed(self, states: Sequence[KinematicState]) -> List[KinematicState]:
        return [s for s in states if s.hits >= self.assoc.confirm_hits and s.status != TrackStatus.LOST]


class BallTracker:
    """Single-entity wrapper that re-uses EntityTrack and re-assigns the id on loss."""

    def __init__(self, cfg: TrackConfig):
        self.cfg = cfg
        self._next_id = 1
        self.track = EntityTrack(self._next_id, cfg)

    def step(self, t: float, m: Optional[Measurement]) -> KinematicState:
        if self.track.status == TrackStatus.LOST and self.track.last is None and m is not None:
            self._next_id += 1
            self.track = EntityTrack(self._next_id, self.cfg)
        if m is None:
            return self.track.predict(t)
        return self.track.update(m)
