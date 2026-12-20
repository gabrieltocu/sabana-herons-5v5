#!/usr/bin/env python3
"""Install and start the 5v5 agent on the virtual robot through Booster's agent-manager API.

Why this tool exists: Booster Studio's "Activate, build, deploy and run agent" refuses to deploy when
the loaded scene has more than one robot and is not the 3v3 profile
("Deployment unavailable in multi-robot mode", front-end guard
`isMultiRobot && runtimeProfile !== "football3v3"`). The agent manager inside the virtual robot has
no such restriction: it is the same component Studio talks to, through the same JSON requests
(`install_agent`, `get_active_agent`, `stop_agent`, `start_agent`), framed exactly as Booster's own
/opt/booster/BoosterAgent/install_agent_client does (TCP 127.0.0.1:6868, 4-byte little-endian
length + JSON). This script sends those requests from inside the container with `docker exec`.

    python3 tools/run_5v5.py start     # install build/<agent>.agent, stop the active agent, start ours
    python3 tools/run_5v5.py status    # active agent, robots in the scene, last log lines
    python3 tools/run_5v5.py logs      # follow the agent log (Ctrl+C to stop)
    python3 tools/run_5v5.py stop      # stop our agent (Booster's default agent is restored)

Prerequisites: the virtual robot is running with the 5v5 scene loaded (Activate in Studio; the
deploy step may fail with the multi-robot message, that is expected), and the agent package exists
in build/ (Studio builds it before the deploy step; or use Studio's "Build agent only").
"""

from __future__ import annotations

import argparse
import glob
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
AGENT_ID = "co.edu.unisabana.sabanaherons5v5"
DEFAULT_AGENT = "com.boosterobotics.default"
REMOTE_IMAGE = "/tmp/sabana_herons_5v5.agent"

# Runs INSIDE the container: one request to the agent manager, framed like install_agent_client.
_CLIENT = r'''
import json, socket, struct, sys
req = json.loads(sys.argv[1])
req.setdefault("params", {}); req.setdefault("app_api_level", 130)
req.setdefault("app_platform", "studio"); req.setdefault("agent_req", None)
data = json.dumps(req).encode()
s = socket.create_connection(("127.0.0.1", 6868), timeout=60)
s.sendall(struct.pack("<I", len(data)) + data)
def rx(n):
    b = b""
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c: raise ConnectionError("agent manager closed the connection")
        b += c
    return b
n = struct.unpack("<I", rx(4))[0]
print(rx(n).decode())
'''


def sh(cmd: list[str], check: bool = True, **kw) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, capture_output=True, text=True, check=check, **kw)


def robot_container() -> str:
    rows = sh(["docker", "ps", "--format", "{{.Names}} {{.Image}}"]).stdout.splitlines()
    for row in rows:
        name, _, image = row.partition(" ")
        if "virtual-robot" in image:
            return name
    sys.exit("No running virtual robot. In Booster Studio select the Virtual robot (and the 5v5 scene) first.")


def request(container: str, req: dict) -> dict:
    out = sh(["docker", "exec", container, "python3", "-c", _CLIENT, json.dumps(req)], check=False)
    if out.returncode != 0:
        raise RuntimeError(f"agent manager request {req.get('request')} failed: {out.stderr.strip()[-400:]}")
    return json.loads(out.stdout.strip().splitlines()[-1])


def scene_robots(container: str) -> list[str]:
    out = sh(["docker", "exec", container, "bash", "-lc", "ps -eo args | grep -o 'booster-motion .*-name robot[0-9]*' | grep -o 'robot[0-9]*$' | sort -V | uniq"], check=False)
    return [r for r in out.stdout.split() if r]


def agent_package() -> Path:
    pkgs = sorted(glob.glob(str(ROOT / "build" / f"{AGENT_ID}-*.agent")), key=lambda p: Path(p).stat().st_mtime)
    if not pkgs:
        sys.exit("No agent package in build/. In Booster Studio run 'Activate, build, deploy and run agent' once "
                 "(the build step succeeds even if the deploy step is refused) or 'Build agent only'.")
    return Path(pkgs[-1])


def active_agent(container: str) -> dict:
    resp = request(container, {"request": "get_active_agent"})
    return ((resp.get("result") or {}).get("agent") or {}) if resp.get("success") else {}


def cmd_start(args) -> int:
    c = robot_container()
    robots = scene_robots(c)
    print(f"virtual robot: {c}; robots in the scene: {', '.join(robots) or 'none'}")
    if len(robots) < 10 and not args.force:
        print("The 5v5 scene does not seem to be loaded (fewer than 10 robots). Load 'Soccer 5v5 (Sabana Herons)' "
              "first, or pass --force (the agent then waits for the missing robots).")
        return 1
    pkg = agent_package()
    print(f"installing {pkg.name} ({pkg.stat().st_size / 1e3:.0f} kB) ...")
    sh(["docker", "cp", str(pkg), f"{c}:{REMOTE_IMAGE}"])
    resp = request(c, {"request": "install_agent", "params": {"image": REMOTE_IMAGE}})
    if not resp.get("success"):
        print(f"install_agent failed: {resp}")
        return 1
    print("  installed")
    cur = active_agent(c)
    if cur.get("id") and cur.get("id") != AGENT_ID and cur.get("running"):
        print(f"stopping active agent {cur['id']} ...")
        resp = request(c, {"request": "stop_agent", "params": {"id": cur["id"]}})
        print("  stopped" if resp.get("success") else f"  stop_agent: {resp}")
    elif cur.get("id") == AGENT_ID and cur.get("running"):
        print("our agent is already running; restarting it")
        request(c, {"request": "stop_agent", "params": {"id": AGENT_ID}})
        time.sleep(1.0)
    resp = request(c, {"request": "start_agent", "params": {"id": AGENT_ID, "debug": False}})
    if not resp.get("success"):
        print(f"start_agent failed: {resp}")
        return 1
    print(f"started {AGENT_ID}; waiting for it to report ...")
    time.sleep(args.wait)
    return cmd_status(args, container=c)


def cmd_stop(args) -> int:
    c = robot_container()
    resp = request(c, {"request": "stop_agent", "params": {"id": AGENT_ID}})
    print("stopped" if resp.get("success") else f"stop_agent: {resp}")
    if args.restore_default:
        resp = request(c, {"request": "start_agent", "params": {"id": DEFAULT_AGENT, "debug": False}})
        print("Booster default agent started" if resp.get("success") else f"start default: {resp}")
    return 0


def latest_log(c: str) -> str:
    out = sh(["docker", "exec", c, "bash", "-lc", f"ls -t /var/log/booster_agent/{AGENT_ID}/agent_*.log 2>/dev/null | head -1"], check=False)
    return out.stdout.strip()


def cmd_status(args, container: str | None = None) -> int:
    c = container or robot_container()
    cur = active_agent(c)
    print(f"active agent: {cur.get('id', '?')} running={cur.get('running')} state={cur.get('agent_state')}")
    print(f"robots in the scene: {', '.join(scene_robots(c)) or 'none'}")
    log = latest_log(c)
    if log:
        out = sh(["docker", "exec", c, "bash", "-lc",
                  f"grep -hE 'Sabana5v5|5v5|SoccerRuntime started|connected|not available|MATCH|GOAL|Referee|tick #|Traceback|Error' {log} | tail -n {args.lines}"],
                 check=False)
        print(f"--- {log}\n{out.stdout.rstrip()}")
    else:
        print("no log for our agent yet")
    return 0


def cmd_logs(args) -> int:
    c = robot_container()
    log = latest_log(c)
    if not log:
        print("no log yet")
        return 1
    subprocess.call(["docker", "exec", c, "tail", "-n", "40", "-F", log])
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("start")
    s.add_argument("--force", action="store_true", help="start even if fewer than 10 robots are present")
    s.add_argument("--wait", type=float, default=12.0)
    s.add_argument("--lines", type=int, default=25)
    t = sub.add_parser("stop")
    t.add_argument("--restore-default", action="store_true", help="start Booster's default agent afterwards")
    st = sub.add_parser("status")
    st.add_argument("--lines", type=int, default=25)
    sub.add_parser("logs")
    args = ap.parse_args()
    return {"start": cmd_start, "stop": cmd_stop, "status": cmd_status, "logs": cmd_logs}[args.cmd](args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
