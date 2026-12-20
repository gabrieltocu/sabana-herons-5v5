#!/usr/bin/env python3
"""Watch (or fake) official HSL GameController traffic. Python 3 standard library only.

    python3 tools/gc_monitor.py                 # print every control packet seen on UDP 3838
    python3 tools/gc_monitor.py --status        # also listen on 3939 and print robot status packets
                                                # (only when the real GameController is NOT running)
    python3 tools/gc_monitor.py --fake          # act as a tiny GameController: broadcast a scripted
                                                # INITIAL -> READY -> SET -> PLAYING match for
                                                # SABANA HERONS (49) vs Invisibles (0), 2 Hz

--fake is for testing the chain without the GameController app; never run it while a real
GameController is running on the same network.
"""

from __future__ import annotations

import argparse
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.hsl_gc import protocol  # noqa: E402


def listen(args) -> None:
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    rx.bind(("", protocol.DATA_PORT))
    socks = [rx]
    if args.status:
        st = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        st.bind(("", protocol.RETURN_PORT))
        socks.append(st)
    print("listening: control :3838" + (" + status :3939" if args.status else "") + "  (Ctrl+C to stop)")
    import select
    while True:
        ready, _, _ = select.select(socks, [], [])
        for s in ready:
            data, addr = s.recvfrom(2048)
            stamp = time.strftime("%H:%M:%S")
            try:
                if s is rx:
                    print(f"{stamp} {addr[0]:>15} {protocol.describe(protocol.parse_control(data))}")
                else:
                    d = protocol.parse_status(data)
                    x, y, th = d["pose"]
                    print(f"{stamp} {addr[0]:>15} STATUS team {d['team']} player {d['player']} fallen={d['fallen']} "
                          f"pose=({x / 1000:.2f},{y / 1000:.2f},{th:.2f}) ball_age={d['ball_age']:.1f}s")
            except protocol.PacketError as exc:
                print(f"{stamp} {addr[0]:>15} not a GameController packet ({len(data)} bytes): {exc}")


def fake(args) -> None:
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    script = [(0, 5), (1, 10), (2, 5), (3, 10_000)]   # (state, seconds): INITIAL, READY, SET, PLAYING
    teams = ({"team_number": 49, "goalkeeper": 1, "field_player_colour": 1},
             {"team_number": 0, "goalkeeper": 1, "field_player_colour": 0})
    print(f"fake GameController: broadcasting to {args.broadcast}:3838 (SABANA HERONS 49 vs Invisibles 0)")
    n, t0 = 0, time.monotonic()
    for state, dur in script:
        end = time.monotonic() + dur
        while time.monotonic() < end:
            el = int(time.monotonic() - t0)
            sec = max(0, int(end - time.monotonic())) if state in (1, 2) else 0
            data = protocol.build_control(packet_number=n, players_per_team=3, state=state, kicking_team=49,
                                          secondary_time=sec, secs_remaining=600 - el, teams=teams)
            tx.sendto(data, (args.broadcast, protocol.DATA_PORT))
            if n % 4 == 0:
                print(protocol.describe(protocol.parse_control(data)), flush=True)
            n += 1
            time.sleep(0.5)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--broadcast", default="255.255.255.255", help="broadcast address for --fake")
    args = ap.parse_args()
    fake(args) if args.fake else listen(args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
