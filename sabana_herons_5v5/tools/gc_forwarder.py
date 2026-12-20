#!/usr/bin/env python3
"""Bridge between the official HSL GameController and the Booster Studio virtual robot.

Run it on the computer where Booster Studio runs (macOS or Linux), next to the
GameController. Python 3 standard library only.

  GameController --UDP broadcast :3838--> [this script] --> 127.0.0.1:3838 (Booster Studio's
      "game control relay") --> virtual robot container :3838 --> sabanaVSbooster agent
  agent --status RGrt--> host.docker.internal:39390 --> [this script] --> GameController :3939

Why it is needed: Docker containers do not receive the LAN broadcast the GameController
sends. Booster Studio already relays anything sent to 127.0.0.1:3838 into the container,
so the only missing piece is moving the broadcast onto 127.0.0.1.

    python3 tools/gc_forwarder.py                 # normal use
    python3 tools/gc_forwarder.py --direct        # skip Studio's relay, send to the container's
                                                  # mapped UDP port (docker port <robot> 3838/udp)
    python3 tools/gc_forwarder.py --gc-ip 192.168.0.110   # where to send robot status (default:
                                                  # the address the control packets come from)
"""

from __future__ import annotations

import argparse
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.hsl_gc import protocol  # noqa: E402


def docker_mapped_port() -> tuple[str, int] | None:
    """Host address of the virtual robot's 3838/udp port (Booster names the container <serial>-k1/-t1)."""
    try:
        names = subprocess.run(["docker", "ps", "--format", "{{.Names}} {{.Image}}"], capture_output=True,
                               text=True, timeout=5).stdout.splitlines()
    except (OSError, subprocess.TimeoutExpired):
        return None
    for line in names:
        name, _, image = line.partition(" ")
        if "virtual-robot" not in image:
            continue
        out = subprocess.run(["docker", "port", name, "3838/udp"], capture_output=True, text=True).stdout.strip()
        if out:
            host, _, port = out.splitlines()[0].rpartition(":")
            return ("127.0.0.1" if host in ("0.0.0.0", "::", "[::]") else host, int(port))
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--listen-port", type=int, default=protocol.DATA_PORT, help="GameController control port (3838)")
    ap.add_argument("--target", default="127.0.0.1:3838", help="where to forward control packets (Studio relay)")
    ap.add_argument("--direct", action="store_true", help="forward straight to the container's mapped port")
    ap.add_argument("--status-port", type=int, default=39390, help="port the agents send status to")
    ap.add_argument("--gc-ip", default=None, help="GameController address for status (default: auto)")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    if args.direct:
        mapped = docker_mapped_port()
        if mapped is None:
            print("ERROR: no running virtual-robot container with a 3838/udp mapping (is the Virtual robot on?)")
            return 1
        target = mapped
    else:
        host, _, port = args.target.rpartition(":")
        target = (host, int(port))

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    try:
        rx.bind(("", args.listen_port))
    except OSError as exc:
        print(f"ERROR: cannot listen on UDP {args.listen_port}: {exc}")
        return 1
    st = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    st.bind(("", args.status_port))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setblocking(False)
    st.setblocking(False)

    print(f"gc_forwarder: GameController broadcast :{args.listen_port} -> {target[0]}:{target[1]}"
          f"{' (Booster Studio relay)' if target == ('127.0.0.1', 3838) else ''}; "
          f"robot status :{args.status_port} -> GameController :{protocol.RETURN_PORT}")
    gc_ip = args.gc_ip
    fwd = status = bad = 0
    last_desc, last_print = "waiting for GameController packets...", 0.0
    import select
    while True:
        ready, _, _ = select.select([rx, st], [], [], 1.0)
        for s in ready:
            try:
                data, addr = s.recvfrom(2048)
            except BlockingIOError:
                continue
            if s is rx:
                if addr[0].startswith("127."):
                    continue                     # our own forward or a local relay echo
                try:
                    pkt = protocol.parse_control(data)
                except protocol.PacketError as exc:
                    bad += 1
                    if bad in (1, 50):
                        print(f"ignored packet from {addr[0]}: {exc}")
                    continue
                tx.sendto(data, target)
                fwd += 1
                if args.gc_ip is None:
                    gc_ip = addr[0]
                last_desc = protocol.describe(pkt)
            else:
                if gc_ip is None or len(data) != protocol.RETURN_SIZE:
                    continue
                tx.sendto(data, (gc_ip, protocol.RETURN_PORT))
                status += 1
        now = time.monotonic()
        if not args.quiet and now - last_print >= 5.0:
            print(f"[{time.strftime('%H:%M:%S')}] forwarded={fwd} status={status} | {last_desc}", flush=True)
            last_print = now


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
