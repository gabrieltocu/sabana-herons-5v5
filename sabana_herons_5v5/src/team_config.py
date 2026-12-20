"""Team configuration for the sabana_herons_5v5 project (one agent process, both teams).

Scene football_5v5_K1 (scene/football_5v5_K1.bscene): home = robot1..robot5 (team 1),
away = robot6..robot10 (team 2). Booster's referee in that scene is configured for 5 players per
team with exactly these rosters (see tools/make_5v5_scene.py).

In the "standard" runtime profile used by this scene, Booster Studio starts the deployed agent
directly (no 3v3 runner, no Booster AI), so src/match5v5.py runs BOTH teams:
  team 1: Sabana Herons v2 (src/main.py, src/heron_player.py, ...)
  team 2: TEAM2_STRATEGY:
          "booster_template" Booster's official soccer_sim template strategy (src/booster_baseline.py)
          "sabana_v2"        Sabana Herons v2 again (mirror match)

GameController (GC_SOURCE, env SOCCER_GC_SOURCE): "auto" (default) follows the official HSL
GameController while its packets arrive, otherwise Booster's referee; "booster"; "hsl".
In the official GameController, home = HSL_TEAM_NUMBER (SABANA HERONS, 49) and away =
HSL_AWAY_TEAM_NUMBER (default 0, "Invisibles"); each team obeys and reports as its own number.
"""

from __future__ import annotations

import os

HOME_ROBOTS = ("robot1", "robot2", "robot3", "robot4", "robot5")
AWAY_ROBOTS = ("robot6", "robot7", "robot8", "robot9", "robot10")
TEAM2_STRATEGY = "booster_template"   # "booster_template" | "sabana_v2"  (env SOCCER_TEAM2_STRATEGY)
STRATEGY_PROFILE = "v2"               # Sabana profile: "v2" | "v1" (env SOCCER_STRATEGY_PROFILE)

# Names used by shared modules (src/main.py logging) and the MATCH / GOAL log lines
TEAM_ID = 1
ROBOT_NAMES = HOME_ROBOTS
OPPONENT_ROBOT_NAMES = AWAY_ROBOTS
CONTROL_HZ = 30.0
TEAM_NAME = "SabanaHeronsV2"
OPPONENT_NAME = "BoosterTemplate"

# Official HSL GameController (github.com/RoboCup-HumanoidSoccerLeague/GameController)
HSL_TEAM_NUMBER = 49            # home: "SABANA HERONS" in the GameController's config/teams.yaml
HSL_AWAY_TEAM_NUMBER = 0        # away: e.g. "Invisibles"; must match the GameController launcher
GC_SOURCE = "auto"              # "auto" | "booster" | "hsl"
GC_UDP_PORT = 3838
GC_TIMEOUT_S = 2.0
GC_SEND_STATUS = True           # both teams report their 5 robots (no proxy reporting needed in 5v5)
GC_STATUS_HOST = "host.docker.internal"
GC_STATUS_PORT = 39390
GC_STATUS_HZ = 1.0
GC_SHOW_OPPONENT = False        # 5v5: team 2 is ours and reports itself
GC_DRIVE_OPPONENT = False       # 5v5: no Booster AI to drive; both teams read the GameController directly


def team2_strategy() -> str:
    value = os.environ.get("SOCCER_TEAM2_STRATEGY", TEAM2_STRATEGY).strip().lower()
    if value not in ("booster_template", "sabana_v2"):
        raise ValueError(f"unknown TEAM2_STRATEGY {value!r}")
    return value


def apply_env() -> None:
    # Only for shared modules that read SOCCER_* at import time; match5v5 builds both configs itself.
    os.environ.setdefault("SOCCER_TEAM_ID", str(TEAM_ID))
    os.environ.setdefault("SOCCER_ROBOT_NAMES", ",".join(ROBOT_NAMES))
    os.environ.setdefault("SOCCER_OPPONENT_ROBOT_NAMES", ",".join(OPPONENT_ROBOT_NAMES))
    os.environ.setdefault("SOCCER_CONTROL_HZ", str(CONTROL_HZ))


def gc_settings() -> dict:
    """GameController settings with environment overrides (SOCCER_GC_*)."""
    env = os.environ
    return {
        "source": env.get("SOCCER_GC_SOURCE", GC_SOURCE).strip().lower(),
        "hsl_team_number": int(env.get("SOCCER_HSL_TEAM_NUMBER", HSL_TEAM_NUMBER)),
        "udp_port": int(env.get("SOCCER_GC_UDP_PORT", GC_UDP_PORT)),
        "timeout": float(env.get("SOCCER_GC_TIMEOUT_S", GC_TIMEOUT_S)),
        "send_status": env.get("SOCCER_GC_SEND_STATUS", "1" if GC_SEND_STATUS else "0") not in ("0", "false", "no"),
        "status_host": env.get("SOCCER_GC_STATUS_HOST", GC_STATUS_HOST),
        "status_port": int(env.get("SOCCER_GC_STATUS_PORT", GC_STATUS_PORT)),
        "status_hz": float(env.get("SOCCER_GC_STATUS_HZ", GC_STATUS_HZ)),
        "show_opponent": GC_SHOW_OPPONENT,
        "drive_opponent": GC_DRIVE_OPPONENT,
    }


def hsl_away_team_number() -> int:
    return int(os.environ.get("SOCCER_HSL_AWAY_TEAM_NUMBER", HSL_AWAY_TEAM_NUMBER))
