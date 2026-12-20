"""Tests for the official HSL GameController support (src/hsl_gc, no ROS / SDK)."""

import importlib.util
import logging
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.framework.types import (  # noqa: E402
    ADULT_FIELD_DIMENSIONS, KICKING_TEAM_NONE, BallState, Context, GameControlState, GameState, Penalty, Pose2D,
    SetPlay, TeamState,
)
from src.hsl_gc import HslGameController, MatchReporter, build_control, build_status, parse_control, parse_status  # noqa: E402
from src.hsl_gc import protocol  # noqa: E402

BOOSTER_ENCODER = Path("/Applications/Booster Studio.app/Contents/Resources/app/booster-native/statics/"
                       "virtual-robot/robocup_sim_src/extensions/game_control/game_control_packet.py")


def _ctx(game=None, team_id=1):
    return Context(now=0.0, dt=1 / 30, team_id=team_id, field=ADULT_FIELD_DIMENSIONS, game=game,
                   ball=BallState(1.0, 0.0, 0.0), teammates={}, opponents={})


def test_sizes_match_official_header():
    # RoboCupGameControlData.h v20: 18-byte head + 2 x (10 + 20 x 3) = 158; return data = 32
    assert protocol.PACKET_SIZE[20] == 158
    assert protocol.PACKET_SIZE[19] == 198
    assert protocol.RETURN_SIZE == 32
    assert len(build_control()) == 158


def test_round_trip_and_mapping_to_simulator_team_numbers():
    data = build_control(packet_number=7, state=3, set_play=6, kicking_team=0, secondary_time=25, secs_remaining=300,
                         teams=({"team_number": 0, "score": 2}, {"team_number": 49, "score": 1, "goalkeeper": 1,
                                                                 "players": [{}, {"penalty": 6, "secs_till_unpenalised": 30}]}))
    pkt = parse_control(data)
    assert pkt.version == 20 and pkt.state == 3 and pkt.teams[1].players[1].penalty == 6
    g = protocol.to_game_control_state(pkt, hsl_team_number=49, team_id=1, last_seen_at=5.0)
    assert g.state == GameState.PLAYING and g.set_play == SetPlay.CORNER_KICK
    assert g.kicking_team == 2                      # the other team (HSL 0) -> simulator team 2
    assert g.get_team_state(1).score == 1 and g.get_team_state(2).score == 2
    assert g.get_player_state(1, 2).penalty == Penalty.PICKED_UP
    assert g.get_player_state(1, 1).penalty == Penalty.NONE
    assert g.secondary_time == 25 and g.last_seen_at == 5.0


def test_our_kickoff_and_team_id_2():
    pkt = parse_control(build_control(state=1, kicking_team=49))
    g1 = protocol.to_game_control_state(pkt, 49, 1, 0.0)
    assert g1.kicking_team == 1 and g1.state == GameState.READY
    g2 = protocol.to_game_control_state(pkt, 49, 2, 0.0)
    assert g2.kicking_team == 2 and g2.teams[0].team_number == 1 and g2.teams[1].team_number == 2
    none = protocol.to_game_control_state(parse_control(build_control(kicking_team=KICKING_TEAM_NONE)), 49, 1, 0.0)
    assert none.kicking_team == KICKING_TEAM_NONE


def test_packet_for_another_game_is_ignored():
    pkt = parse_control(build_control(teams=({"team_number": 5}, {"team_number": 24})))
    assert protocol.to_game_control_state(pkt, 49, 1, 0.0) is None


def test_rejects_bad_packets():
    with pytest.raises(protocol.PacketError):
        parse_control(b"RGme" + bytes([12]) + bytes(100))       # Booster robocup_demo-era version 12
    with pytest.raises(protocol.PacketError):
        parse_control(build_control()[:-1])
    with pytest.raises(protocol.PacketError):
        parse_control(b"XXXX" + bytes(154))


def test_status_round_trip():
    d = parse_status(build_status(2, 49, False, (1500.0, -200.0, 0.5), 0.1, (300.0, 0.0)))
    assert d["player"] == 2 and d["team"] == 49 and d["fallen"] == 0 and d["version"] == 4
    assert d["pose"][0] == pytest.approx(1500.0) and d["ball_age"] == pytest.approx(0.1)


def test_status_for_player_uses_robot_frame():
    player = SimpleNamespace(id=3, pose=Pose2D(1.0, 0.0, 1.5707963), is_fallen=True)
    ctx = Context(now=2.0, dt=0.03, team_id=1, field=ADULT_FIELD_DIMENSIONS, ball=BallState(1.0, 1.0, 1.5))
    d = parse_status(protocol.status_for_player(player, ctx, 49, 2.0))
    assert d["fallen"] == 1 and d["ball_age"] == pytest.approx(0.5)
    assert d["ball"][0] == pytest.approx(1000.0, abs=1) and d["ball"][1] == pytest.approx(0.0, abs=1)


def test_apply_auto_falls_back_to_booster_referee_when_stale():
    gc = HslGameController(source="auto", timeout=0.05)
    booster_game = GameControlState(state=GameState.SET)
    ctx = _ctx(booster_game)
    assert gc.apply(ctx).game is booster_game and not gc.active
    gc._packet, gc._packet_at = parse_control(build_control(state=3, teams=({"team_number": 49}, {"team_number": 0}))), time.monotonic()
    assert gc.apply(ctx).game.state == GameState.PLAYING and gc.active
    time.sleep(0.08)
    assert gc.apply(ctx).game is booster_game and not gc.active


def test_apply_modes_booster_and_hsl():
    booster_game = GameControlState(state=GameState.PLAYING)
    assert HslGameController(source="booster").apply(_ctx(booster_game)).game is booster_game
    assert HslGameController(source="hsl").apply(_ctx(booster_game)).game is None   # no packets -> stopped


def test_match_reporter_logs_goals(caplog):
    rep = MatchReporter("SabanaHerons", "BoosterAI")
    mk = lambda a, b: _ctx(GameControlState(state=GameState.PLAYING, teams=(TeamState(team_number=1, score=a), TeamState(team_number=2, score=b))))
    with caplog.at_level(logging.INFO):
        rep.update(mk(0, 0), "booster")
        rep.update(mk(1, 0), "booster")
    assert any("GOAL! SabanaHerons scores: SabanaHerons 1 - 0 BoosterAI" in r.getMessage() for r in caplog.records)


@pytest.mark.skipif(not BOOSTER_ENCODER.is_file(), reason="Booster Studio not installed")
def test_decodes_packets_from_booster_simulator_encoder():
    """Booster's referee encodes version 19; our decoder must read it byte for byte."""
    spec = importlib.util.spec_from_file_location("booster_gc_packet", BOOSTER_ENCODER)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    raw = mod.encode_control_message({
        "header": "RGme", "version": 19, "packetNumber": 9, "playersPerTeam": 3, "competitionType": 2,
        "state": 3, "setPlay": 4, "kickingTeam": 2, "secsRemaining": 351, "secondaryTime": 45,
        "teams": [{"number": 1, "score": 1, "goalkeeper": 1, "players": [{}, {"penalty": 1, "secsTillUnpenalized": 28}]},
                  {"number": 2, "score": 3}],
    })
    pkt = parse_control(raw)
    assert pkt.version == 19 and pkt.secs_remaining == 351 and pkt.kicking_team == 2
    assert pkt.teams[0].players[1].penalty == 1 and pkt.teams[0].players[1].secs_till_unpenalised == 28
    assert (pkt.teams[0].score, pkt.teams[1].score) == (1, 3)


# ---------------------------------------------------------------------- Booster AI bridge

BOOSTER_AI_AGENT = Path("/Applications/Booster Studio.app/Contents/Resources/app/booster-native/statics/"
                        "ai-agent/football3v3/com.booster.default3v3ai.agent")


def _hsl_game_for_team1():
    data = build_control(state=3, set_play=4, kicking_team=0, secondary_time=20, secs_remaining=420,
                         teams=({"team_number": 49, "score": 2, "goalkeeper": 1},
                                {"team_number": 0, "score": 1, "goalkeeper": 1,
                                 "players": [{}, {"penalty": 10, "secs_till_unpenalised": 40}]}))
    return protocol.to_game_control_state(parse_control(data), 49, 1, 0.0)


def test_booster_json_is_tagged_and_ignored_by_its_own_subscription():
    from src.hsl_gc.booster_bridge import game_state_to_booster_json, is_ours
    js = game_state_to_booster_json(_hsl_game_for_team1(), 3)
    assert is_ours(js) and not is_ours('{"version":19,"state":"INITIAL"}')


@pytest.mark.skipif(not BOOSTER_AI_AGENT.is_file(), reason="Booster Studio not installed")
def test_booster_ai_decoder_reads_our_json(tmp_path):
    """Decode our JSON with the real SoccerAI decoder shipped inside Booster Studio."""
    import zipfile
    from src.hsl_gc.booster_bridge import game_state_to_booster_json
    base = "agent/com_booster_default3v3ai/lib/python3.10/site-packages/com_booster_default3v3ai/soccer_framework/"
    pkg = tmp_path / "booster_ai_sf"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("")
    with zipfile.ZipFile(BOOSTER_AI_AGENT) as z:
        for name in ("types.py", "game_state.py"):
            (pkg / name).write_bytes(z.read(base + name))
    sys.path.insert(0, str(tmp_path))
    try:
        from booster_ai_sf.game_state import game_control_state_from_json
    finally:
        sys.path.remove(str(tmp_path))
    g = game_control_state_from_json(game_state_to_booster_json(_hsl_game_for_team1(), 3))
    assert g.state.value == "PLAYING" and g.set_play.value == "THROW_IN" and g.kicking_team == 2
    assert g.players_per_team == 3 and g.secondary_time == 20 and g.secs_remaining == 420
    team2 = next(t for t in g.teams if t.team_number == 2)        # Booster's AI is team 2
    assert team2.score == 1 and team2.players[1].penalty.value == "PUSHING"
    assert team2.players[1].secs_till_unpenalised == 40
    assert next(t for t in g.teams if t.team_number == 1).score == 2


def test_opponent_status_is_in_their_own_frame():
    from src.framework.types import RobotState
    robot = RobotState(player_id=2, pose=Pose2D(3.0, 1.0, 3.14159265))      # facing our goal
    ctx = Context(now=1.0, dt=0.03, team_id=1, field=ADULT_FIELD_DIMENSIONS, ball=BallState(2.0, 1.0, 1.0))
    d = parse_status(protocol.status_for_opponent(robot, ctx, 0, 1.0))
    assert d["team"] == 0 and d["player"] == 2
    assert d["pose"][0] == pytest.approx(-3000.0) and d["pose"][1] == pytest.approx(-1000.0)
    assert abs(d["pose"][2]) < 1e-3                                          # +x = towards our goal
    assert d["ball"][0] == pytest.approx(1000.0, abs=1) and d["ball"][1] == pytest.approx(0.0, abs=1)


def test_bridge_without_ros_is_a_no_op():
    from src.hsl_gc.booster_bridge import BoosterRefereeBridge
    b = BoosterRefereeBridge()
    b.update('{"source":"hsl-gc"}')     # no ROS node on a dev machine: must not raise
    assert b.published == 0
