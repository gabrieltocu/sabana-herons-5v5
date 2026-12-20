#!/usr/bin/env python3
"""Validate scene/football_5v5_K1.bscene with Booster's OWN simulator code (not a re-implementation).

Runs inside an environment that can import Booster Studio's `robocup_sim_src` (it needs MuJoCo):
  * inside the virtual robot container (has everything), or
  * on the host with a venv:  python3 -m venv /tmp/mjvenv && /tmp/mjvenv/bin/pip install mujoco==3.10.0 numpy pillow pyyaml opencv-python-headless
    then: /tmp/mjvenv/bin/python tools/validate_5v5_scene.py

Checks: manifest rules (core.scene_packager.read_scene_manifest), zip member safety
(core.package_validation.validate_zip_entries), full scene load + MuJoCo compile with the robots
attached (core.scene_packager.load_package), the referee roster (extensions.game_control.
soccer_context.build_soccer_context), and a physics timing comparison with Booster's 3v3 scene.
"""
import json, os, sys, time, types, zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
SCENE = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "scene" / "football_5v5_K1.bscene"
SIM_SRC_CANDIDATES = [
    Path("/Applications/Booster Studio.app/Contents/Resources/app/booster-native/statics/virtual-robot/robocup_sim_src"),
    Path(os.environ.get("BOOSTER_SIM_SRC", "/nonexistent")),
]
LIB = Path.home() / "Library/Application Support/Booster Studio/simulator-library"

src = next((p for p in SIM_SRC_CANDIDATES if p.is_dir()), None)
if src is None:
    sys.exit("set BOOSTER_SIM_SRC to Booster's robocup_sim_src directory")
sys.path.insert(0, str(src))
os.environ.setdefault("BOOSTER_SIM_LIBRARY_ROOT", str(LIB))
if "zopfli" not in sys.modules:   # only needed to WRITE packages; reading never calls it
    try:
        import zopfli  # noqa: F401
    except ImportError:
        sys.modules["zopfli"] = types.SimpleNamespace(zlib=types.SimpleNamespace(compress=None))

import mujoco  # noqa: E402
from core.package_validation import validate_zip_entries  # noqa: E402
from core.scene_packager import load_package, read_scene_manifest  # noqa: E402
from extensions.game_control.soccer_context import build_soccer_context  # noqa: E402

ok = True
def check(label, cond, detail=""):
    global ok
    ok &= bool(cond)
    print(f"[{'PASS' if cond else 'FAIL'}] {label}{(' - ' + detail) if detail else ''}")

m = read_scene_manifest(str(SCENE))
check("manifest accepted by core.scene_packager", True, f"id={m.id} profile={m.runtime_profile} robots={len(m.robot_instances)}")
check("10 robot instances", len(m.robot_instances) == 10)
with zipfile.ZipFile(SCENE) as z:
    validate_zip_entries(z.infolist(), required_members={"manifest.json", "extensions.json", "model.mjspec.zip", "thumbnail.webp"})
    check("zip members accepted by core.package_validation", True)
    ext = json.loads(z.read("extensions.json"))
gc = next(e["params"] for e in ext if e["name"] == "game_control" and e["point"] == "extension_process")
ctx = build_soccer_context(players_per_team=int(gc["players_per_team"]), home_robots=gc["home_robots"],
                           away_robots=gc["away_robots"], home_team_number=1, away_team_number=2)
check("referee roster accepted by build_soccer_context", len(ctx.robots) == 10,
      f"players_per_team={ctx.players_per_team}")

def timed_load(path):
    t0 = time.time()
    scene = load_package(str(path))
    load_s = time.time() - t0
    model = scene.model
    data = mujoco.MjData(model)
    t0 = time.time()
    for _ in range(500):
        mujoco.mj_step(model, data)
    step_ms = (time.time() - t0) / 500 * 1000
    trunks = sorted(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(model.nbody)
                    if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) or "").endswith("_Trunk"))
    return load_s, step_ms, model, trunks

load_s, step_ms, model, trunks = timed_load(SCENE)
check("scene loads and compiles in MuJoCo (core.scene_packager.load_package)", True,
      f"{load_s:.1f}s, bodies={model.nbody}, dof={model.nv}, timestep={model.opt.timestep * 1000:.1f} ms")
check("robot1..robot10 attached", trunks == sorted(f"robot{i}_Trunk" for i in range(1, 11)), ", ".join(trunks))
ref = LIB / "scenes" / "football_match_pitch_6_K1.bscene"
if ref.is_file():
    _, ref_ms, ref_model, _ = timed_load(ref)
    print(f"[INFO] physics step (passive, no controllers): 3v3 {ref_ms:.2f} ms vs 5v5 {step_ms:.2f} ms "
          f"(x{step_ms / max(ref_ms, 1e-9):.2f}); real time needs < {model.opt.timestep * 1000:.1f} ms per step")
print("RESULT:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
