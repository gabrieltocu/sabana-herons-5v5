"""Tests for the 5v5 project: scene package, team construction, draw isolation (no ROS / SDK)."""

import hashlib
import json
import sys
import threading
import types
import zipfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
_baf = types.ModuleType("booster_agent_framework")
_baf.AgentBase = type("AgentBase", (), {"__init__": lambda self, *a, **k: None})
_baf.AgentFeatures = type("AgentFeatures", (), {"__init__": lambda self, *a, **k: None})
sys.modules.setdefault("booster_agent_framework", _baf)

SCENE = ROOT / "scene" / "football_5v5_K1.bscene"


@pytest.fixture(scope="module")
def scene():
    if not SCENE.is_file():
        pytest.skip("scene not generated (python3 tools/make_5v5_scene.py)")
    with zipfile.ZipFile(SCENE) as z:
        return {"names": set(z.namelist()), "manifest": json.loads(z.read("manifest.json")),
                "extensions": json.loads(z.read("extensions.json")), "thumb": z.read("thumbnail.webp")}


def test_scene_members_and_user_rules(scene):
    m = scene["manifest"]
    assert scene["names"] == {"manifest.json", "extensions.json", "model.mjspec.zip", "thumbnail.webp"}
    assert m["id"] == "football_5v5_K1" and m["runtime_profile"] == "standard" and m["type"] == "scene"
    assert m["origin"] == "user" and m["deletable"] is True and m["is_default"] is False
    assert not any(k in m for k in ("builtin_id", "builtin_revision", "display_order"))
    assert m["scene_policy"] == {"entry": "selectable", "switch_away": True, "edit": True}
    assert m["thumbnail"]["sha256"] == hashlib.sha256(scene["thumb"]).hexdigest()


def test_scene_has_ten_robots_split_by_side(scene):
    robots = scene["manifest"]["robot_instances"]
    names = [r["name"] for r in robots]
    assert names == [f"robot{i}" for i in range(1, 11)]
    assert all(r["root_body"] == f"{r['name']}_Trunk" and r["asset_key"] == "robot_k1" for r in robots)
    assert all(r["pos"][0] < 0 for r in robots[:5]) and all(r["pos"][0] > 0 for r in robots[5:])


def test_referee_roster_is_five_per_team(scene):
    gc = next(e["params"] for e in scene["extensions"] if e["name"] == "game_control" and e["point"] == "extension_process")
    assert gc["players_per_team"] == "5"
    assert gc["home_robots"] == "robot1:1,robot2:2,robot3:3,robot4:4,robot5:5"
    assert gc["away_robots"] == "robot6:1,robot7:2,robot8:3,robot9:4,robot10:5"
    assert gc["publish_transport"] == "json_string" and gc["json_topic"] == "/soccer/game_controller"
    assert gc["ground_truth_enabled"] == "true" and gc["away_ground_truth_mirror"] == "true"


def test_build_teams_configs():
    from src import match5v5
    from src.heron_player import HeronPlayer
    from src.player import Player
    t1, t2 = match5v5.build_teams(lambda: None)
    assert (t1.config.team_id, t2.config.team_id) == (1, 2)
    assert t1.config.robot_names == tuple(f"robot{i}" for i in range(1, 6))
    assert t2.config.robot_names == tuple(f"robot{i}" for i in range(6, 11))
    assert t1.config.opponent_robot_names == t2.config.robot_names
    assert t1.player_class is HeronPlayer and t2.player_class is Player      # default: Booster template
    assert (t1.hsl_number, t2.hsl_number) == (49, 0)


def test_build_teams_mirror(monkeypatch):
    from src import match5v5
    from src.heron_player import HeronPlayer
    monkeypatch.setenv("SOCCER_TEAM2_STRATEGY", "sabana_v2")
    t1, t2 = match5v5.build_teams(lambda: None)
    assert t2.player_class is HeronPlayer


def test_debugdraw_suppression_is_per_thread():
    from src.framework import debugdraw
    calls = []
    old = debugdraw._impl
    debugdraw._impl = types.SimpleNamespace(point=lambda *a: calls.append(threading.current_thread().name))
    try:
        t = threading.Thread(target=lambda: (debugdraw.suppress_in_this_thread(), debugdraw.point(0, 0)), name="team2")
        t.start(); t.join()
        debugdraw.point(0, 0)
    finally:
        debugdraw._impl = old
    assert calls == [threading.current_thread().name]


def test_lazy_backend_retries_until_the_robot_exists():
    import time
    from src import match5v5

    class Real:
        def __init__(self):
            self.mode, self.fall_down_state, self.fall_down_recoverable, self.cmds = "walk", "normal", False, []

        def set_velocity(self, *a):
            self.cmds.append(a)

        def close(self):
            pass

    attempts = []

    def factory(pid, name):
        attempts.append(name)
        if len(attempts) < 3:
            raise RuntimeError("LocoClient failed to discover services")   # robot not in the scene yet
        return Real()

    old = match5v5._LazyBackend.RETRY_S
    match5v5._LazyBackend.RETRY_S = 0.01
    try:
        b = match5v5._LazyBackend(7, "robot7", factory)
        b.set_velocity(1.0, 0.0, 0.0)              # before connection: silently ignored
        deadline = time.time() + 2.0
        while not b.connected and time.time() < deadline:
            time.sleep(0.01)
        assert b.connected and len(attempts) == 3 and b.mode == "walk"
        b.set_velocity(0.5, 0.0, 0.0)
        assert b._real.cmds == [(0.5, 0.0, 0.0)]
        b.close()
    finally:
        match5v5._LazyBackend.RETRY_S = old


def test_lazy_backend_reports_not_ready_while_disconnected():
    from src import match5v5
    b = match5v5._LazyBackend(1, "robot1", lambda pid, name: (_ for _ in ()).throw(RuntimeError("absent")))
    try:
        assert b.mode is None and b.fall_down_state is None and not b.connected
        b.kick(0.0, 3.0, 0.2, 0.0)
        b.request_mode("walk")
        b.release_kick()
        b.get_up()
    finally:
        b.close()


def test_run_tool_speaks_the_agent_manager_framing():
    """tools/run_5v5.py's in-container client must frame requests like Booster's install_agent_client."""
    import importlib.util
    import json
    import socket
    import struct
    import subprocess
    import threading
    spec = importlib.util.spec_from_file_location("run_5v5", ROOT / "tools" / "run_5v5.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]
    seen = {}

    def serve():
        conn, _ = srv.accept()
        with conn:
            n = struct.unpack("<I", conn.recv(4))[0]
            buf = b""
            while len(buf) < n:
                buf += conn.recv(n - len(buf))
            seen["req"] = json.loads(buf)
            reply = json.dumps({"success": True, "result": {"agent": {"id": "x", "running": True}}}).encode()
            conn.sendall(struct.pack("<I", len(reply)) + reply)

    t = threading.Thread(target=serve)
    t.start()
    client = tool._CLIENT.replace("6868", str(port))
    out = subprocess.run([sys.executable, "-c", client, json.dumps({"request": "get_active_agent"})],
                         capture_output=True, text=True, timeout=10)
    t.join(5)
    srv.close()
    assert json.loads(out.stdout)["success"] is True
    assert seen["req"]["request"] == "get_active_agent" and seen["req"]["app_api_level"] == 130
    assert seen["req"]["params"] == {} and "agent_req" in seen["req"]
