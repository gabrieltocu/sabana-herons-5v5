#!/usr/bin/env python3
"""Offline 5 vs 5 dry run of src/match5v5.py (no Booster Studio, no ROS).

Both team objects built by match5v5.build_teams() play one fake match at 30 Hz. Robots live in
world coordinates; team 1 sees the world as is and team 2 sees it mirrored (x -> -x, y -> -y,
theta + pi), exactly like Booster's referee publishes ground truth for the away team
(away_ground_truth_mirror = true). Commanded velocities move the robots with a crude model.

  python3 tools/dryrun_5v5.py              # Booster's referee (scripted), team 2 = TEAM2_STRATEGY
  python3 tools/dryrun_5v5.py --hsl        # official GameController v20 packets over localhost
                                           # (home 49 vs away 0, away kick-off); Booster's referee frozen
  SOCCER_TEAM2_STRATEGY=sabana_v2 python3 tools/dryrun_5v5.py   # mirror match
"""

from __future__ import annotations

import argparse
import math
import socket
import sys
import time
import types
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
baf = types.ModuleType("booster_agent_framework")
baf.AgentBase = type("AgentBase", (), {"__init__": lambda self, *a, **k: None})
baf.AgentFeatures = type("AgentFeatures", (), {"__init__": lambda self, *a, **k: None})
sys.modules.setdefault("booster_agent_framework", baf)

from src.framework.types import (  # noqa: E402
    ADULT_FIELD_DIMENSIONS, KICKING_TEAM_NONE, BallState, Context, GameControlState, GameState, Pose2D, RobotState,
    TeamState,
)
from src.hsl_gc import HslGameController, build_control, parse_status  # noqa: E402
from src import match5v5, team_config  # noqa: E402

HSL_STATE = {GameState.INITIAL: 0, GameState.READY: 1, GameState.SET: 2, GameState.PLAYING: 3, GameState.FINISHED: 4}


class FakeBackend:
    def __init__(self):
        self.mode, self.fall_down_state, self.fall_down_recoverable = "walk", "normal", False
        self.cmds, self.kicks = [], 0
        self.last = (0.0, 0.0, 0.0)

    def set_velocity(self, vx, vy, vyaw):
        assert all(math.isfinite(v) for v in (vx, vy, vyaw)), "non-finite velocity"
        self.cmds.append((vx, vy, vyaw))
        self.last = (vx, vy, vyaw)

    def kick(self, direction, power, bx, by):
        assert math.isfinite(direction) and 1.0 <= power <= 10.0
        self.kicks += 1
        self.last = (0.0, 0.0, 0.0)

    def release_kick(self):
        pass

    def request_mode(self, mode):
        self.mode = mode

    def get_up(self):
        pass

    def close(self):
        pass


def referee(t: float) -> GameControlState:
    """Scripted Booster referee: INITIAL 0-2 s, READY 2-9 s (team 2 kicks off), SET 9-11, PLAYING."""
    teams = (TeamState(team_number=1, goalkeeper=1), TeamState(team_number=2, goalkeeper=1))
    if t < 2:
        return GameControlState(state=GameState.INITIAL, teams=teams)
    if t < 9:
        return GameControlState(state=GameState.READY, kicking_team=2, teams=teams)
    if t < 11:
        return GameControlState(state=GameState.SET, kicking_team=2, teams=teams)
    if t < 15:
        return GameControlState(state=GameState.PLAYING, kicking_team=2, secondary_time=int(15 - t) + 1, teams=teams)
    return GameControlState(state=GameState.PLAYING, teams=teams)


def mirror(p: Pose2D) -> Pose2D:
    return Pose2D(-p.x, -p.y, math.atan2(math.sin(p.theta + math.pi), math.cos(p.theta + math.pi)))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hsl", action="store_true")
    ap.add_argument("--duration", type=float, default=45.0)
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    gc = None
    status_rx = gc_tx = None
    if args.hsl:
        status_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        status_rx.bind(("127.0.0.1", 0))
        status_rx.setblocking(False)
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
        probe.close()
        gc = HslGameController(source="hsl", hsl_team_number=49, udp_port=port, send_status=True,
                               status_host="127.0.0.1", status_port=status_rx.getsockname()[1], status_hz=5.0,
                               show_opponent=False, drive_opponent=False)
        assert gc.start()
        gc_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    team1, team2 = match5v5.build_teams(lambda: gc)
    teams = (team1, team2)
    players, backends, stores = {}, {}, {}
    for team in teams:
        tid = team.config.team_id
        backends[tid] = {pid: FakeBackend() for pid in team.config.player_ids}
        players[tid] = [team.player_class(pid, team.config, backends[tid][pid]) for pid in team.config.player_ids]
        stores[tid] = SimpleNamespace()
        team.init_store(stores[tid])

    # world poses: home robots on the y=+5 touchline, away on y=-5 (like the scene)
    world = {(1, k): Pose2D(-(1.0 + k), 5.0, -math.pi / 2) for k in range(1, 6)}
    world.update({(2, k): Pose2D(1.0 + k, -5.0, math.pi / 2) for k in range(1, 6)})
    dt = 1 / 30.0
    phases_seen = {1: set(), 2: set()}
    roles_seen = set()
    moved_in_ready = {}
    for k in range(int(args.duration / dt)):
        t = k * dt
        g = referee(t)
        if t < 15:
            bx, by = 0.0, 0.0
        elif t < 18:
            bx, by = -1.0 - 2.0 * (t - 15), 0.5        # rolls towards team 1's goal
        else:
            bx, by = 2.5, -1.0
        if args.hsl:
            kick = {1: 49, 2: 0}.get(g.kicking_team, KICKING_TEAM_NONE)
            pkt = build_control(packet_number=k, players_per_team=7, state=HSL_STATE[g.state], kicking_team=kick,
                                secondary_time=g.secondary_time, secs_remaining=600 - int(t),
                                teams=({"team_number": 49, "goalkeeper": 1}, {"team_number": 0, "goalkeeper": 1}))
            before = gc.packets
            gc_tx.sendto(pkt, ("127.0.0.1", gc.udp_port))
            deadline = time.monotonic() + 0.2
            while gc.packets == before and time.monotonic() < deadline:
                time.sleep(0.001)
            g = GameControlState(state=GameState.INITIAL, teams=g.teams)   # Booster's referee frozen

        for team in teams:
            tid = team.config.team_id
            own = {pid: world[(tid, pid)] for pid in team.config.player_ids}
            opp = {pid: world[(3 - tid, pid)] for pid in range(1, 6)}
            ball = (bx, by)
            if tid == 2:                                       # away team sees a mirrored world
                own = {pid: mirror(p) for pid, p in own.items()}
                opp = {pid: mirror(p) for pid, p in opp.items()}
                ball = (-bx, -by)
            ctx = Context(now=t, dt=dt, team_id=tid, field=ADULT_FIELD_DIMENSIONS, game=g,
                          ball=BallState(ball[0], ball[1], t),
                          teammates={pid: RobotState(pid, p, t) for pid, p in own.items()},
                          opponents={pid: RobotState(pid, p, t) for pid, p in opp.items()})
            for p in players[tid]:
                p.context = ctx
            team.play(ctx, players[tid], stores[tid])
            phase = getattr(stores[tid], "cur_phase", None)
            if phase is not None:
                phases_seen[tid].add(phase.value)
            for p in players[tid]:
                if tid == 1 or team2_is_sabana():
                    roles_seen.add(getattr(p, "role", "none"))
            # integrate the last command in the team's own frame, then store in world frame
            for pid in team.config.player_ids:
                vx, vy, vyaw = backends[tid][pid].last
                pose = own[pid]
                c, s = math.cos(pose.theta), math.sin(pose.theta)
                newp = Pose2D(pose.x + (c * vx - s * vy) * dt, pose.y + (s * vx + c * vy) * dt, pose.theta + vyaw * dt)
                if 2 <= t < 9 and math.hypot(vx, vy) > 0.05:
                    moved_in_ready[(tid, pid)] = True
                world[(tid, pid)] = mirror(newp) if tid == 2 else newp
        if args.verbose and k % 60 == 0:
            line = " ".join(f"T{tid}P{p.id}:{p.action}" for tid in (1, 2) for p in players[tid])
            print(f"t={t:4.1f} {g.state.value:8s} {line}"[:230])

    print("== 5v5 dry run finished without exceptions")
    for tid in (1, 2):
        kicks = sum(b.kicks for b in backends[tid].values())
        commanded = sum(1 for b in backends[tid].values() if b.cmds)
        print(f"team {tid} ({teams[tid - 1].label}, {type(players[tid][0]).__name__}): phases={sorted(phases_seen[tid])} "
              f"robots commanded={commanded}/5 kicks={kicks} moved in READY={sum(1 for key in moved_in_ready if key[0] == tid)}/5")
    print("Sabana roles seen:", sorted(roles_seen))
    ok = all(all(b.cmds for b in backends[tid].values()) for tid in (1, 2))
    ok &= all(sum(1 for key in moved_in_ready if key[0] == tid) == 5 for tid in (1, 2))
    ok &= {"gk", "striker", "open_support"} <= roles_seen and bool({"off_ball_support", "defender"} & roles_seen)
    ok &= all(sum(b.kicks for b in backends[tid].values()) > 0 for tid in (1, 2))
    if args.hsl:
        ok &= "our_kickoff" not in phases_seen[1] and "opp_kickoff" in phases_seen[1]
        statuses = []
        while True:
            try:
                statuses.append(parse_status(status_rx.recv(64)))
            except (BlockingIOError, OSError):
                break
        gc.stop()
        seen = sorted({(s["team"], s["player"]) for s in statuses})
        print(f"HSL packets: {gc.packets}; status from (team, player): {seen}")
        ok &= {(49, i) for i in range(1, 6)} <= set(seen) and {(0, i) for i in range(1, 6)} <= set(seen)
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def team2_is_sabana() -> bool:
    return team_config.team2_strategy() == "sabana_v2"


if __name__ == "__main__":
    raise SystemExit(main())
