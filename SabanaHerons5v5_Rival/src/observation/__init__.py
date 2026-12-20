"""Observation v2 (lite) for the Booster Studio soccer agent.

Pure Python, no ROS / SDK dependencies, so it is unit-tested on any machine.

- kinematics: per-entity tracks (capture-timestamped position, derived velocity /
  acceleration with validity flags, PREDICTED / LOST status). Same specification
  as SabanaHerons2/tools/observation_reference/kinematics.py.
- world_model: feeds the simulator ground truth (Context) into the trackers every
  frame and exposes ball prediction (rolling direction, crossing of our goal
  line, time to intercept) and opponent velocities to the strategy.
"""

from .kinematics import (
    BallTracker,
    EntityTrack,
    KinematicState,
    Measurement,
    RejectReason,
    TrackConfig,
    TrackStatus,
)
from .world_model import BallPrediction, WorldModel

__all__ = [
    "BallPrediction",
    "BallTracker",
    "EntityTrack",
    "KinematicState",
    "Measurement",
    "RejectReason",
    "TrackConfig",
    "TrackStatus",
    "WorldModel",
]
