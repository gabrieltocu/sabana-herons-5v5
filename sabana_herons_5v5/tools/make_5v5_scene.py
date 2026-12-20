#!/usr/bin/env python3
"""Build the 5 vs 5 Booster Studio scene `football_5v5_K1.bscene` from Booster's 3v3 scene.

Booster Studio ships one soccer-match scene (`football_match_pitch_6_K1`, 6 K1 robots, runtime
profile "football3v3", read-only, driven by the hard-wired 3v3 runner). This script derives a
user scene from it (Python standard library only):

* manifest.json: 10 `robot_instances` (robot1..robot5 home, robot6..robot10 away), runtime profile
  "standard" (no 3v3 runner, the deployed agent is started directly), editable/selectable user
  scene (origin "user", deletable, no builtin identity), as required by Booster's
  core/scene_packager.py.
* extensions.json: the same referee ("game_control") and replay extensions as the 3v3 scene, with
  players_per_team = 5 and rosters robot1:1..robot5:5 / robot6:1..robot10:5, JSON referee on
  /soccer/game_controller and ground truth for every robot (team 2 mirrored), exactly the topics
  Booster's agent framework reads.
* model.mjspec.zip (field, goals, lights) and thumbnail.webp: copied unchanged. Robots are not in
  the MuJoCo model; the simulator attaches them from robot_instances when the scene loads.

    python3 tools/make_5v5_scene.py                       # -> scene/football_5v5_K1.bscene
    python3 tools/make_5v5_scene.py --source <3v3.bscene> --out <file>
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import zipfile
from pathlib import Path

LIBRARY = Path.home() / "Library/Application Support/Booster Studio/simulator-library/scenes"
LINUX_LIBRARIES = [Path.home() / ".config/Booster Studio/simulator-library/scenes",
                   Path.home() / ".local/share/Booster Studio/simulator-library/scenes"]
SOURCE_NAME = "football_match_pitch_6_K1.bscene"
SCENE_ID = "football_5v5_K1"
PLAYERS = 5
HOME_COLOR = [1.0, 0.34509798884391785, 0.3921569883823395, 1.0]   # Booster's team-1 red
AWAY_COLOR = [0.24313700199127197, 0.6235290169715881, 1.0, 1.0]    # Booster's team-2 blue
# Yaw -90 deg (home, on the y=+5 touchline, facing the field) / +90 deg (away, y=-5): Booster's quats.
HOME_QUAT = [0.7073882691671998, 0.0, 0.0, -0.706825181105366]
AWAY_QUAT = [0.7073882691671998, 0.0, 0.0, 0.706825181105366]
MEMBERS = ("manifest.json", "extensions.json", "model.mjspec.zip", "thumbnail.webp")


def default_source() -> Path:
    for root in [LIBRARY, *LINUX_LIBRARIES]:
        if (root / SOURCE_NAME).is_file():
            return root / SOURCE_NAME
    raise SystemExit(f"cannot find {SOURCE_NAME}; pass --source (Booster Studio's simulator-library/scenes)")


def robot_instances(template: dict) -> list[dict]:
    """robot1..5 on the home touchline (x = -2..-6, y = +5), robot6..10 on the away one (x = +2..+6, y = -5).

    Same layout idea as Booster's 3v3 scene (robots wait beside the field and walk to their
    READY positions when the referee says READY).
    """
    out = []
    for i in range(1, 2 * PLAYERS + 1):
        home = i <= PLAYERS
        k = i if home else i - PLAYERS
        x = -(1.0 + k) if home else (1.0 + k)
        y = 5.0 if home else -5.0
        r = dict(template)
        r.update({
            "name": f"robot{i}", "root_body": f"robot{i}_Trunk",
            "pos": [x, y, -0.15], "quat": HOME_QUAT if home else AWAY_QUAT,
            "color": HOME_COLOR if home else AWAY_COLOR,
        })
        out.append(r)
    return out


def build(source: Path, out: Path) -> dict:
    with zipfile.ZipFile(source) as z:
        names = set(z.namelist())
        missing = [m for m in MEMBERS if m not in names]
        if missing:
            raise SystemExit(f"{source} is missing {missing}")
        manifest = json.loads(z.read("manifest.json"))
        extensions = json.loads(z.read("extensions.json"))
        model = z.read("model.mjspec.zip")
        thumb = z.read("thumbnail.webp")

    template = next(r for r in manifest["robot_instances"] if r["name"] == "robot1")
    manifest.update({
        "id": SCENE_ID,
        "name": "Soccer 5v5 (Sabana Herons)",
        "version": "1.0.0",
        "author": "Sabana Herons",
        "description": "K1 5v5 soccer match: robot1-5 (home) vs robot6-10 (away), Booster referee for 5 players per team",
        "robot_instances": robot_instances({k: v for k, v in template.items() if k not in ("name", "root_body", "pos", "quat", "color")}),
        "runtime_profile": "standard",
        "scene_policy": {"entry": "selectable", "switch_away": True, "edit": True},
        "legacy_fallback": "football",
        "is_default": False,
        "origin": "user",
        "deletable": True,
    })
    for key in ("builtin_id", "builtin_revision", "display_order"):
        manifest.pop(key, None)
    manifest["thumbnail"]["sha256"] = hashlib.sha256(thumb).hexdigest()

    home = ",".join(f"robot{i}:{i}" for i in range(1, PLAYERS + 1))
    away = ",".join(f"robot{i + PLAYERS}:{i}" for i in range(1, PLAYERS + 1))
    gc = next(e for e in extensions if e["point"] == "extension_process" and e["name"] == "game_control")
    gc["params"].update({
        "players_per_team": str(PLAYERS), "home_robots": home, "away_robots": away,
        "initial_home_team_name": "Sabana Herons", "initial_away_team_name": "Opponent",
        "publish_transport": "json_string", "json_topic": "/soccer/game_controller",
        "ground_truth_enabled": "true", "ground_truth_robot_scope": "all_robots",
        "home_ground_truth_mirror": "false", "away_ground_truth_mirror": "true",
    })

    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp")
    with zipfile.ZipFile(tmp, "w") as z:
        for name, data, method in (
            ("manifest.json", json.dumps(manifest, indent=2).encode() + b"\n", zipfile.ZIP_DEFLATED),
            ("extensions.json", json.dumps(extensions, indent=2).encode() + b"\n", zipfile.ZIP_DEFLATED),
            ("model.mjspec.zip", model, zipfile.ZIP_STORED),       # already compressed
            ("thumbnail.webp", thumb, zipfile.ZIP_STORED),
        ):
            info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            info.external_attr = 0o100644 << 16                     # regular file, rw-r--r--
            info.compress_type = method
            z.writestr(info, data)
    tmp.replace(out)
    return {"manifest": manifest, "extensions": extensions}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=None, help=f"Booster's {SOURCE_NAME}")
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "scene" / f"{SCENE_ID}.bscene")
    args = ap.parse_args()
    src = args.source or default_source()
    info = build(src, args.out)
    m = info["manifest"]
    gc = next(e for e in info["extensions"] if e["name"] == "game_control" and e["point"] == "extension_process")
    print(f"wrote {args.out} ({args.out.stat().st_size / 1e6:.1f} MB) from {src}")
    print(f"  id={m['id']} profile={m['runtime_profile']} robots={[r['name'] for r in m['robot_instances']]}")
    print(f"  referee: players_per_team={gc['params']['players_per_team']} home={gc['params']['home_robots']} "
          f"away={gc['params']['away_robots']}")


if __name__ == "__main__":
    main()
