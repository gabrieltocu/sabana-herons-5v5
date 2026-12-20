"""Official HSL GameController wire format (pure Python, no ROS).

Layout copied from RoboCup-HumanoidSoccerLeague/GameController
game_controller_msgs/headers/RoboCupGameControlData.h (all little-endian, no padding):

  RoboCupGameControlData  "RGme", version 20, 158 bytes, UDP broadcast to port 3838
    header[4] version packetNumber playersPerTeam competitionType stopped gamePhase
    state setPlay firstHalf kickingTeam (u8 x10) secsRemaining secondaryTime (i16 x2)
    TeamInfo teams[2]:
      teamNumber fieldPlayerColour goalkeeperColour goalkeeper score penaltyShot (u8 x6)
      singleShots messageBudget (u16 x2)
      RobotInfo players[20]: penalty secsTillUnpenalised cautions (u8 x3)

  RoboCupGameControlReturnData  "RGrt", version 4, 32 bytes, UDP unicast to port 3939
    header[4] version playerNum teamNum fallen (u8 x4) pose[3] ballAge ball[2] (f32 x6)

Version 19 (what Booster's simulator referee encodes, RobotInfo has an extra
`warnings` byte, 198 bytes) is decoded too.

`to_game_control_state` converts a packet into the framework's GameControlState in
the same team-number space Booster's referee uses (our team = team_id, the other = 3 - team_id),
so the strategy code does not need to know which referee is in charge.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple

from ..framework.types import (
    KICKING_TEAM_NONE,
    CompetitionType,
    GameControlState,
    GamePhase,
    GameState,
    Penalty,
    PlayerState,
    SetPlay,
    TeamState,
)

HEADER = b"RGme"
RETURN_HEADER = b"RGrt"
VERSION = 20
RETURN_VERSION = 4
MAX_NUM_PLAYERS = 20
DATA_PORT = 3838
RETURN_PORT = 3939

_HEAD = struct.Struct("<4s10Bhh")          # 18 bytes
_TEAM_HEAD = struct.Struct("<6BHH")        # 10 bytes
_RETURN = struct.Struct("<4s4B6f")         # 32 bytes
_ROBOT_SIZE = {20: 3, 19: 4}

PACKET_SIZE = {v: _HEAD.size + 2 * (_TEAM_HEAD.size + MAX_NUM_PLAYERS * n) for v, n in _ROBOT_SIZE.items()}
RETURN_SIZE = _RETURN.size

COMPETITION = {0: CompetitionType.SMALL, 1: CompetitionType.MIDDLE, 2: CompetitionType.LARGE}
GAME_PHASE = {0: GamePhase.NORMAL, 1: GamePhase.PENALTY_SHOOT_OUT, 2: GamePhase.EXTRA_TIME, 3: GamePhase.TIMEOUT}
STATE = {0: GameState.INITIAL, 1: GameState.READY, 2: GameState.SET, 3: GameState.PLAYING, 4: GameState.FINISHED}
SET_PLAY = {
    0: SetPlay.NONE, 1: SetPlay.DIRECT_FREE_KICK, 2: SetPlay.INDIRECT_FREE_KICK, 3: SetPlay.PENALTY_KICK,
    4: SetPlay.THROW_IN, 5: SetPlay.GOAL_KICK, 6: SetPlay.CORNER_KICK,
}
# The framework's Penalty enum has no MOTION_IN_STOP / CAUTIONED; both still take the robot
# out of play, so they map to the closest penalised value (any value != NONE = penalised).
PENALTY = {
    0: Penalty.NONE, 1: Penalty.ILLEGAL_POSITIONING, 2: Penalty.MOTION_IN_SET, 3: Penalty.MOTION_IN_SET,
    4: Penalty.LOCAL_GAME_STUCK, 5: Penalty.INCAPABLE_ROBOT, 6: Penalty.PICKED_UP, 7: Penalty.BALL_HOLDING,
    8: Penalty.LEAVING_THE_FIELD, 9: Penalty.PLAYING_WITH_ARMS_HANDS, 10: Penalty.PUSHING,
    11: Penalty.PICKED_UP, 12: Penalty.SENT_OFF, 13: Penalty.SUBSTITUTE,
}


@dataclass(frozen=True)
class RobotInfo:
    penalty: int = 0
    secs_till_unpenalised: int = 0
    warnings: int = 0
    cautions: int = 0


@dataclass(frozen=True)
class TeamInfo:
    team_number: int = 0
    field_player_colour: int = 0
    goalkeeper_colour: int = 0
    goalkeeper: int = 0
    score: int = 0
    penalty_shot: int = 0
    single_shots: int = 0
    message_budget: int = 0
    players: Tuple[RobotInfo, ...] = ()


@dataclass(frozen=True)
class ControlPacket:
    version: int
    packet_number: int
    players_per_team: int
    competition_type: int
    stopped: int
    game_phase: int
    state: int
    set_play: int
    first_half: int
    kicking_team: int
    secs_remaining: int
    secondary_time: int
    teams: Tuple[TeamInfo, TeamInfo]

    def team(self, number: int) -> Optional[TeamInfo]:
        return next((t for t in self.teams if t.team_number == number), None)


class PacketError(ValueError):
    pass


# ---------------------------------------------------------------------- control message


def parse_control(data: bytes) -> ControlPacket:
    """Decode a RoboCupGameControlData packet (version 20 or 19)."""
    if len(data) < _HEAD.size or data[:4] != HEADER:
        raise PacketError("not a RGme GameController packet")
    version = data[4]
    if version not in _ROBOT_SIZE:
        raise PacketError(f"unsupported GameController version {version} (expected 20 or 19)")
    if len(data) != PACKET_SIZE[version]:
        raise PacketError(f"version {version} packet must be {PACKET_SIZE[version]} bytes, got {len(data)}")
    head = _HEAD.unpack_from(data, 0)
    off = _HEAD.size
    n = _ROBOT_SIZE[version]
    teams: List[TeamInfo] = []
    for _ in range(2):
        th = _TEAM_HEAD.unpack_from(data, off)
        off += _TEAM_HEAD.size
        players = []
        for _ in range(MAX_NUM_PLAYERS):
            raw = data[off:off + n]
            off += n
            if n == 3:
                players.append(RobotInfo(penalty=raw[0], secs_till_unpenalised=raw[1], cautions=raw[2]))
            else:
                players.append(RobotInfo(penalty=raw[0], secs_till_unpenalised=raw[1], warnings=raw[2], cautions=raw[3]))
        teams.append(TeamInfo(*th, players=tuple(players)))
    return ControlPacket(*head[1:], teams=(teams[0], teams[1]))


def build_control(
    *, version: int = VERSION, packet_number: int = 0, players_per_team: int = 3, competition_type: int = 0,
    stopped: int = 0, game_phase: int = 0, state: int = 0, set_play: int = 0, first_half: int = 1,
    kicking_team: int = KICKING_TEAM_NONE, secs_remaining: int = 600, secondary_time: int = 0,
    teams: Tuple[dict, dict] = ({"team_number": 49}, {"team_number": 0}),
) -> bytes:
    """Encode a control packet (used by tests and tools/gc_monitor.py --fake)."""
    n = _ROBOT_SIZE[version]
    out = bytearray(_HEAD.pack(HEADER, version, packet_number & 0xFF, players_per_team, competition_type, stopped,
                               game_phase, state, set_play, first_half, kicking_team, secs_remaining, secondary_time))
    for t in teams:
        out += _TEAM_HEAD.pack(t.get("team_number", 0), t.get("field_player_colour", 0), t.get("goalkeeper_colour", 0),
                               t.get("goalkeeper", 1), t.get("score", 0), t.get("penalty_shot", 0),
                               t.get("single_shots", 0), t.get("message_budget", 1200))
        players = list(t.get("players", ()))[:MAX_NUM_PLAYERS]
        players += [{}] * (MAX_NUM_PLAYERS - len(players))
        for p in players:
            if n == 3:
                out += bytes((p.get("penalty", 0), p.get("secs_till_unpenalised", 0), p.get("cautions", 0)))
            else:
                out += bytes((p.get("penalty", 0), p.get("secs_till_unpenalised", 0), p.get("warnings", 0), p.get("cautions", 0)))
    return bytes(out)


def to_game_control_state(pkt: ControlPacket, hsl_team_number: int, team_id: int, last_seen_at: float) -> Optional[GameControlState]:
    """Map a packet to the framework state, renumbering teams to the simulator's 1/2.

    Returns None when the packet is not about our team (another game on the network).
    """
    ours = pkt.team(hsl_team_number)
    if ours is None:
        return None
    other_id = 2 if team_id == 1 else 1
    theirs = next(t for t in pkt.teams if t is not ours)

    def team_state(t: TeamInfo, number: int) -> TeamState:
        return TeamState(
            team_number=number, field_player_colour=t.field_player_colour, goalkeeper_colour=t.goalkeeper_colour,
            goalkeeper=t.goalkeeper, score=t.score, penalty_shot=t.penalty_shot, single_shots=t.single_shots,
            message_budget=t.message_budget,
            players=tuple(PlayerState(penalty=PENALTY.get(p.penalty, Penalty.PICKED_UP),
                                      secs_till_unpenalised=p.secs_till_unpenalised,
                                      warnings=p.warnings, cautions=p.cautions) for p in t.players),
        )

    if pkt.kicking_team == hsl_team_number:
        kicking = team_id
    elif pkt.kicking_team == KICKING_TEAM_NONE:
        kicking = KICKING_TEAM_NONE
    else:
        kicking = other_id
    teams = (team_state(ours, team_id), team_state(theirs, other_id))
    if team_id != 1:
        teams = (teams[1], teams[0])
    return GameControlState(
        packet_number=pkt.packet_number,
        players_per_team=pkt.players_per_team,
        competition_type=COMPETITION.get(pkt.competition_type, CompetitionType.SMALL),
        stopped=bool(pkt.stopped),
        game_phase=GAME_PHASE.get(pkt.game_phase, GamePhase.NORMAL),
        state=STATE.get(pkt.state, GameState.INITIAL),
        set_play=SET_PLAY.get(pkt.set_play, SetPlay.NONE),
        first_half=bool(pkt.first_half),
        kicking_team=kicking,
        secs_remaining=pkt.secs_remaining,
        secondary_time=pkt.secondary_time,
        teams=teams,
        last_seen_at=last_seen_at,
    )


# ---------------------------------------------------------------------- status message


def build_status(
    player_num: int, team_num: int, fallen: bool, pose_mm_rad: Tuple[float, float, float],
    ball_age_s: float = -1.0, ball_rel_mm: Tuple[float, float] = (0.0, 0.0),
) -> bytes:
    """Encode RoboCupGameControlReturnData (robot -> GameController, port 3939)."""
    x, y, th = pose_mm_rad
    return _RETURN.pack(RETURN_HEADER, RETURN_VERSION, player_num, team_num, 1 if fallen else 0,
                        float(x), float(y), float(th), float(ball_age_s), float(ball_rel_mm[0]), float(ball_rel_mm[1]))


def parse_status(data: bytes) -> dict:
    if len(data) != RETURN_SIZE or data[:4] != RETURN_HEADER:
        raise PacketError("not a RGrt status packet")
    h, ver, player, team, fallen, x, y, th, age, bx, by = _RETURN.unpack(data)
    return {"version": ver, "player": player, "team": team, "fallen": fallen,
            "pose": (x, y, th), "ball_age": age, "ball": (bx, by)}


def status_for_player(player, ctx, team_num: int, now: float) -> Optional[bytes]:
    """Status packet for one framework Player using the simulator's team-relative frame."""
    pose = getattr(player, "pose", None)
    if pose is None:
        return None
    ball = getattr(ctx, "ball", None)
    age, rel = -1.0, (0.0, 0.0)
    if ball is not None:
        dx, dy = ball.x - pose.x, ball.y - pose.y
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        rel = ((dx * c + dy * s) * 1000.0, (-dx * s + dy * c) * 1000.0)
        age = max(0.0, now - float(getattr(ball, "last_seen_at", now)))
    return build_status(player.id, team_num, bool(getattr(player, "is_fallen", False)),
                        (pose.x * 1000.0, pose.y * 1000.0, pose.theta), age, rel)


def status_for_opponent(robot, ctx, team_num: int, now: float) -> Optional[bytes]:
    """Status packet on behalf of an opponent robot (Booster's AI never sends its own).

    `robot` is a framework RobotState in OUR team-relative frame; the GameController expects each
    robot's own frame (+x towards the goal it attacks), i.e. rotated by 180 degrees. Fallen state is
    unknown for opponents and reported as 0.
    """
    pose = getattr(robot, "pose", None)
    if pose is None:
        return None
    x, y = -pose.x, -pose.y
    th = math.atan2(math.sin(pose.theta + math.pi), math.cos(pose.theta + math.pi))
    ball = getattr(ctx, "ball", None)
    age, rel = -1.0, (0.0, 0.0)
    if ball is not None:
        dx, dy = -ball.x - x, -ball.y - y
        c, s = math.cos(th), math.sin(th)
        rel = ((dx * c + dy * s) * 1000.0, (-dx * s + dy * c) * 1000.0)
        age = max(0.0, now - float(getattr(ball, "last_seen_at", now)))
    return build_status(robot.player_id, team_num, False, (x * 1000.0, y * 1000.0, th), age, rel)


# ---------------------------------------------------------------------- display


_STATE_NAMES = {0: "INITIAL", 1: "READY", 2: "SET", 3: "PLAYING", 4: "FINISHED"}
_SET_PLAY_NAMES = {0: "", 1: "DIRECT_FREE_KICK", 2: "INDIRECT_FREE_KICK", 3: "PENALTY_KICK", 4: "THROW_IN",
                   5: "GOAL_KICK", 6: "CORNER_KICK"}


def describe(pkt: ControlPacket) -> str:
    a, b = pkt.teams
    sp = _SET_PLAY_NAMES.get(pkt.set_play, str(pkt.set_play))
    kick = "none" if pkt.kicking_team == KICKING_TEAM_NONE else str(pkt.kicking_team)
    return (f"v{pkt.version} #{pkt.packet_number:3d} {_STATE_NAMES.get(pkt.state, pkt.state)}"
            f"{'/' + sp if sp else ''}{' STOPPED' if pkt.stopped else ''} kick={kick} "
            f"half={'1' if pkt.first_half else '2'} t={pkt.secs_remaining}s sec={pkt.secondary_time}s "
            f"| team {a.team_number}: {a.score}  -  team {b.team_number}: {b.score}")
