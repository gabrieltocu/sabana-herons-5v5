"""Per-project team configuration (edited by tools/make_variants.sh for each folder).

The Booster framework reads the team from environment variables
(SOCCER_TEAM_ID, SOCCER_ROBOT_NAMES, SOCCER_OPPONENT_ROBOT_NAMES, see
framework/config.py). Booster Studio does not expose an easy way to set them per
project, so each project folder carries its own defaults here and applies them
with os.environ.setdefault() before the agent is created. Variables already set
in the environment always win.

Scene football3v3 (football_match_pitch_6_K1): team 1 = robot1..robot3, team 2 = robot4..robot6.
5v5 (robots added in the scene): team 1 = robot1..robot5, team 2 = robot6..robot10.
"""

from __future__ import annotations

import os

TEAM_ID = 2
ROBOT_NAMES = ("robot6", "robot7", "robot8", "robot9", "robot10",)
OPPONENT_ROBOT_NAMES = ("robot1", "robot2", "robot3", "robot4", "robot5",)
CONTROL_HZ = 30.0
TEAM_NAME = "BoosterBaseline5v5"


def apply_env() -> None:
    os.environ.setdefault("SOCCER_TEAM_ID", str(TEAM_ID))
    os.environ.setdefault("SOCCER_ROBOT_NAMES", ",".join(ROBOT_NAMES))
    os.environ.setdefault("SOCCER_OPPONENT_ROBOT_NAMES", ",".join(OPPONENT_ROBOT_NAMES))
    os.environ.setdefault("SOCCER_CONTROL_HZ", str(CONTROL_HZ))
