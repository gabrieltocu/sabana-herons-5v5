#!/usr/bin/env python3
"""Live score / state of Booster's simulator referee (the built-in GameControl HTTP API).

The virtual robot exposes GET /status on container port 38383; Docker maps it to a random
host port, which this script finds with `docker port`. Python 3 standard library only.

    python3 tools/match_score.py            # print once
    python3 tools/match_score.py --watch    # print every 2 s, plus a line for each goal
    python3 tools/match_score.py --json     # raw /status JSON
"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
import urllib.request


def status_url() -> str | None:
    try:
        rows = subprocess.run(["docker", "ps", "--format", "{{.Names}} {{.Image}}"], capture_output=True,
                              text=True, timeout=5).stdout.splitlines()
    except (OSError, subprocess.TimeoutExpired):
        return None
    for row in rows:
        name, _, image = row.partition(" ")
        if "virtual-robot" in image:
            out = subprocess.run(["docker", "port", name, "38383/tcp"], capture_output=True, text=True).stdout.strip()
            if out:
                port = out.splitlines()[0].rpartition(":")[2]
                return f"http://127.0.0.1:{port}/status"
    return None


def fetch(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=3) as r:
        return json.load(r)


def line(st: dict, home: str, away: str) -> str:
    m = st.get("match") or {}
    g = m.get("game") or {}
    s = m.get("score") or {}
    t = g.get("timeRemaining")
    sp = g.get("setPlay") or ""
    return (f"{home} {s.get('home', 0)} - {s.get('away', 0)} {away} | {g.get('phase', '?')} {g.get('state', '?')}"
            f"{'/' + sp if sp and sp not in ('none', 'noSetPlay') else ''}{' STOPPED' if g.get('stopped') else ''}"
            f" | {int(t) if isinstance(t, (int, float)) else '?'}s left | match {m.get('status', '?')}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--home", default="SabanaHerons (team 1)")
    ap.add_argument("--away", default="BoosterAI (team 2)")
    args = ap.parse_args()
    url = status_url()
    if url is None:
        print("No running virtual robot found (start Booster Studio and select the Virtual robot).")
        return 1
    last = None
    while True:
        try:
            st = fetch(url)
        except OSError as exc:
            print(f"cannot read {url}: {exc}")
            return 1
        if args.json:
            print(json.dumps(st, indent=1))
            return 0
        score = (st.get("match") or {}).get("score") or {}
        cur = (score.get("home", 0), score.get("away", 0))
        if last is not None and cur != last:
            print(f"*** GOAL {'home' if cur[0] > last[0] else 'away'} ***")
        last = cur
        print(time.strftime("%H:%M:%S"), line(st, args.home, args.away), flush=True)
        if not args.watch:
            return 0
        time.sleep(2.0)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
