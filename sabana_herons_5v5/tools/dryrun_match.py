#!/usr/bin/env python3
"""Offline dry run of the SabanaHerons agent strategy (no Booster Studio, no ROS).

Stubs `booster_agent_framework` and gives each player a fake backend that records
commands, then runs play() at 30 Hz through a scripted match:

  0-3 s   INITIAL            (everyone stops)
  3-8 s   READY              (walk to ready positions)
  8-10 s  SET
  10-14 s PLAYING, our kick-off (secondary_time > 0)
  14-40 s PLAYING normal: ball rolls towards our goal, then sits in the opponent half

It asserts that play() never raises, that every role acts, and that the goalkeeper
switches to "gk:intercept" while the ball rolls at our goal.

    python3 tools/dryrun_match.py            # summary
    python3 tools/dryrun_match.py --verbose  # per-second actions
    python3 tools/dryrun_match.py --hsl      # same match, but the referee is the official
                                             # HSL GameController format (v20 UDP packets on
                                             # localhost); Booster's referee stays at INITIAL
"""

from __future__ import annotations

import argparse
import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# --------------------------------------------------------------------------- stubs
baf = types.ModuleType("booster_agent_framework")


class _AgentBase:  # minimal stand-in for booster_agent_framework.AgentBase
    def __init__(self, features=None):
        self.logger = SimpleNamespace(info=print, warn=print, warning=print, error=print)


class _AgentFeatures:
    def __init__(self, *a, **k):
        pass


baf.AgentBase = _AgentBase
baf.AgentFeatures = _AgentFeatures
sys.modules["booster_agent_framework"] = baf

from src.framework.types import (  # noqa: E402
    ADULT_FIELD_DIMENSIONS, BallState, Context, GameControlState, GameState, Pose2D, RobotState, SetPlay, TeamState,
)
from src.heron_player import HeronPlayer  # noqa: E402
import socket  # noqa: E402
import time  # noqa: E402

import src.main as agent_main  # noqa: E402
from src.hsl_gc import HslGameController, build_control, parse_status  # noqa: E402
from src.main import SabanaHeronsAgent, init_store  # noqa: E402

HSL_STATE = {GameState.INITIAL: 0, GameState.READY: 1, GameState.SET: 2, GameState.PLAYING: 3, GameState.FINISHED: 4}


class FakeBackend:
    """Records commands; always in walk mode and upright."""

    def __init__(self):
        self.mode = "walk"
        self.fall_down_state = "normal"
        self.fall_down_recoverable = False
        self.cmds = []
        self.kicks = 0

    def set_velocity(self, vx, vy, vyaw):
        assert all(math.isfinite(v) for v in (vx, vy, vyaw)), "non-finite velocity command"
        self.cmds.append((vx, vy, vyaw))

    def kick(self, direction, power, bx, by):
        assert math.isfinite(direction) and 1.0 <= power <= 10.0
        self.kicks += 1

    def release_kick(self):
        pass

    def request_mode(self, mode):
        self.mode = mode

    def get_up(self):
        pass

    def close(self):
        pass


def game_state(state, kicking_team=255, secondary_time=0, set_play=SetPlay.NONE, stopped=False):
    return GameControlState(state=state, kicking_team=kicking_team, secondary_time=secondary_time,
                            set_play=set_play, stopped=stopped,
                            teams=(TeamState(team_number=1, goalkeeper=1), TeamState(team_number=2, goalkeeper=1)),
                            last_seen_at=0.0)


def scripted_world(t):
    """Return (game, ball(x,y), opponents{id:(x,y)}) for time t."""
    if t < 3.0:
        g = game_state(GameState.INITIAL)
    elif t < 8.0:
        g = game_state(GameState.READY, kicking_team=1)
    elif t < 10.0:
        g = game_state(GameState.SET, kicking_team=1)
    elif t < 14.0:
        g = game_state(GameState.PLAYING, kicking_team=1, secondary_time=int(14 - t) + 1)
    else:
        g = game_state(GameState.PLAYING)
    # ball: centre until 14 s, then rolls towards our goal for 6 s, then rests in opponent half
    if t < 14.0:
        ball = (0.0, 0.0)
    elif t < 16.0:
        s = t - 14.0
        ball = (-1.0 - 3.0 * s, 0.15 * s)  # shot at our goal: -3 m/s
    elif t < 20.0:
        ball = (-6.5, 0.3)                  # saved / resting near our goal line
    else:
        ball = (3.0, -1.0)
    opps = {1: (2.5 + 0.2 * math.sin(t), 0.5), 2: (4.0, -2.0), 3: (6.0, 0.0), 4: (1.0, 2.5), 5: (3.0, 3.0)}
    return g, ball, opps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--players", type=int, default=3, choices=(3, 5))
    ap.add_argument("--hsl", action="store_true", help="drive the match with official GameController packets")
    args = ap.parse_args()

    gc_tx = status_rx = None
    if args.hsl:
        status_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        status_rx.bind(("127.0.0.1", 0))
        status_rx.settimeout(0.0)
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 0))
        gc_port = probe.getsockname()[1]
        probe.close()
        agent_main._gc = HslGameController(source="hsl", hsl_team_number=49, udp_port=gc_port, timeout=2.0,
                                           send_status=True, status_host="127.0.0.1",
                                           status_port=status_rx.getsockname()[1], status_hz=5.0)
        assert agent_main._gc.start(), "could not bind the HSL test port"
        gc_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    n_players = args.players
    cfg = SimpleNamespace(team_id=1, robot_names=tuple(f"robot{i}" for i in range(1, n_players + 1)), player_ids=tuple(range(1, n_players + 1)))
    backends = {pid: FakeBackend() for pid in cfg.player_ids}
    players = [HeronPlayer(pid, cfg, backends[pid]) for pid in cfg.player_ids]
    store = SimpleNamespace()
    init_store(store)

    poses = {1: Pose2D(-6.0, 0.0, 0.0), 2: Pose2D(-2.0, 1.0, 0.0), 3: Pose2D(-2.5, -1.5, 0.0), 4: Pose2D(-4.0, 2.5, 0.0), 5: Pose2D(-4.5, -2.5, 0.0)}
    poses = {pid: poses[pid] for pid in cfg.player_ids}
    dt = 1 / 30.0
    n = int(args.duration / dt)
    actions_seen = {}
    gk_intercept_frames = 0
    roles_seen = set()
    for k in range(n):
        t = k * dt
        g, (bx, by), opps = scripted_world(t)
        if args.hsl:
            # the official GameController says what scripted_world says (team 1 -> HSL team 49) ...
            kick = 49 if g.kicking_team == 1 else 255
            pkt = build_control(packet_number=k, state=HSL_STATE[g.state], kicking_team=kick,
                                secondary_time=g.secondary_time, secs_remaining=600 - int(t),
                                teams=({"team_number": 49, "goalkeeper": 1}, {"team_number": 0, "goalkeeper": 1}))
            before = agent_main._gc.packets
            gc_tx.sendto(pkt, ("127.0.0.1", agent_main._gc.udp_port))
            deadline = time.monotonic() + 0.2
            while agent_main._gc.packets == before and time.monotonic() < deadline:
                time.sleep(0.001)
            # ... while Booster's simulator referee is stuck in INITIAL
            g = game_state(GameState.INITIAL)
        opps = {pid: xy for pid, xy in opps.items() if pid <= n_players}
        # crude motion model: each player moves 1.2 m/s towards the last commanded velocity direction
        for p in players:
            b = backends[p.id]
            if b.cmds:
                vx, vy, vyaw = b.cmds[-1]
                pose = poses[p.id]
                c, s = math.cos(pose.theta), math.sin(pose.theta)
                wx, wy = c * vx - s * vy, s * vx + c * vy
                poses[p.id] = Pose2D(pose.x + wx * dt, pose.y + wy * dt, pose.theta + vyaw * dt)
        ctx = Context(
            now=t, dt=dt, team_id=1, field=ADULT_FIELD_DIMENSIONS, game=g,
            ball=BallState(x=bx, y=by, last_seen_at=t),
            teammates={pid: RobotState(player_id=pid, pose=poses[pid], last_seen_at=t) for pid in cfg.player_ids},
            opponents={pid: RobotState(player_id=pid, pose=Pose2D(x, y, math.pi), last_seen_at=t) for pid, (x, y) in opps.items()},
        )
        for p in players:
            p.context = ctx
        SabanaHeronsAgent.play(ctx, players, store)
        for p in players:
            actions_seen.setdefault(p.id, set()).add(p.action)
            roles_seen.add(p.role)
            if p.action == "gk:intercept":
                gk_intercept_frames += 1
        if args.verbose and k % 30 == 0:
            pred = store.world.prediction
            print(f"t={t:5.1f} phase={store.cur_phase.value:13s} ball=({bx:5.2f},{by:5.2f}) v={pred.speed:4.2f} "
                  + " ".join(f"P{p.id}:{p.role}:{p.action}" for p in players))

    print("== dry run finished without exceptions")
    print("roles seen:", sorted(roles_seen))
    for pid, acts in actions_seen.items():
        print(f"player {pid}: {sorted(acts)}  kicks={backends[pid].kicks} cmds={len(backends[pid].cmds)}")
    print(f"gk:intercept frames while ball rolled at our goal: {gk_intercept_frames}")
    ok = (
        {"gk", "striker", "open_support"} <= roles_seen
        and (n_players == 3 or {"off_ball_support", "defender"} & roles_seen)
        and gk_intercept_frames > 0
        and any(b.kicks > 0 for b in backends.values())
        and all(len(b.cmds) > 0 for b in backends.values())
    )
    if args.hsl:
        statuses = []
        while True:
            try:
                statuses.append(parse_status(status_rx.recv(64)))
            except (BlockingIOError, OSError):
                break
        agent_main._gc.stop()
        teams_players = sorted({(s["team"], s["player"]) for s in statuses})
        print(f"HSL packets received by the agent: {agent_main._gc.packets}, status packets sent back: "
              f"{len(statuses)} from (team, player) {teams_players}")
        ok = ok and agent_main._gc.packets > 0 and {(49, pid) for pid in cfg.player_ids} <= set(teams_players)
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
