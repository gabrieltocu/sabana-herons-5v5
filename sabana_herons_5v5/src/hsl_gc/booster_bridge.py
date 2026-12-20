"""Make Booster's SoccerAI (team 2) obey the official GameController too.

Booster's AI only reads the ROS 2 topic /soccer/game_controller (std_msgs/String JSON, the
latest message wins) and can't be configured. While the official GameController is in charge,
this bridge publishes the GameController state on that same topic, in Booster's JSON format
(teams renumbered 1 = us, 2 = them). Every message carries "source": "hsl-gc".

Booster's own referee keeps publishing there every 0.5 s. To keep its messages from winning,
the bridge republishes immediately after each foreign message, and also at PUBLISH_HZ. If
Booster's scoreboard is never started, its referee only repeats INITIAL and does nothing on the
field, so the only side effect is a few-millisecond INITIAL blip every 0.5 s.

When the GameController goes silent, the bridge stops publishing and Booster's referee is in
charge again within 0.5 s. ROS is imported lazily, so tests and dry runs never need it.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Optional

_log = logging.getLogger(__name__)

TOPIC = "/soccer/game_controller"
MARKER = "hsl-gc"
PUBLISH_HZ = 10.0


def game_state_to_booster_json(game, players_per_team: int) -> str:
    """Serialize a framework GameControlState exactly like Booster's referee JSON (+ source tag)."""
    return json.dumps({
        "version": 19,
        "packetNumber": game.packet_number,
        "playersPerTeam": players_per_team,
        "competitionType": game.competition_type.value,
        "stopped": game.stopped,
        "gamePhase": game.game_phase.value,
        "state": game.state.value,
        "setPlay": game.set_play.value,
        "firstHalf": game.first_half,
        "kickingTeam": game.kicking_team,
        "secsRemaining": game.secs_remaining,
        "secondaryTime": game.secondary_time,
        "teams": [{
            "teamNumber": t.team_number,
            "fieldPlayerColour": t.field_player_colour,
            "goalkeeperColour": t.goalkeeper_colour,
            "goalkeeper": t.goalkeeper,
            "score": t.score,
            "penaltyShot": t.penalty_shot,
            "singleShots": t.single_shots,
            "messageBudget": t.message_budget,
            "players": [{"penalty": p.penalty.value, "secsTillUnpenalised": p.secs_till_unpenalised,
                         "warnings": p.warnings, "cautions": p.cautions} for p in t.players],
        } for t in sorted(game.teams, key=lambda t: t.team_number)],
        "source": MARKER,
    }, separators=(",", ":"))


def is_ours(data: str) -> bool:
    return f'"source":"{MARKER}"' in data


class BoosterRefereeBridge:
    def __init__(self, topic: str = TOPIC, publish_hz: float = PUBLISH_HZ) -> None:
        self.topic = topic
        self.period = 1.0 / max(0.5, publish_hz)
        self._lock = threading.Lock()
        self._json: Optional[str] = None
        self._last_pub = 0.0
        self._node = None
        self._pub = None
        self._sub = None
        self._msg_type = None
        self._failed = False
        self.published = 0
        self.overrides = 0

    def try_install(self) -> bool:
        """Attach to the framework's ROS node (available once the runtime has started)."""
        if self._pub is not None:
            return True
        if self._failed:
            return False
        try:
            from ..framework import debugdraw
            impl = getattr(debugdraw, "_impl", None)
            node = getattr(impl, "_node", None)
            if node is None:
                return False                       # runtime not started yet: try next frame
            from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
            from std_msgs.msg import String
            qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                             durability=QoSDurabilityPolicy.VOLATILE, reliability=QoSReliabilityPolicy.RELIABLE)
            self._msg_type = String
            self._pub = node.create_publisher(String, self.topic, qos)
            self._sub = node.create_subscription(String, self.topic, self._on_message, qos)
            self._node = node
            _log.info("Booster AI bridge ready: will publish the official GameController state on %s", self.topic)
            return True
        except Exception as exc:                   # never break the match for this
            self._failed = True
            _log.warning("Booster AI bridge disabled: %s", exc)
            return False

    def update(self, data: Optional[str]) -> None:
        """Called every frame: the JSON to enforce, or None to give the topic back to Booster's referee."""
        if not self.try_install():
            return
        with self._lock:
            was = self._json is not None
            self._json = data
        if (data is not None) != was:
            _log.info("Booster AI now follows: %s", "official HSL GameController" if data else "Booster simulator referee")
        if data is not None and time.monotonic() - self._last_pub >= self.period:
            self._publish(data)

    def _on_message(self, msg) -> None:
        data = str(msg.data)
        if is_ours(data):
            return
        with self._lock:
            enforced = self._json
        if enforced is not None:
            self.overrides += 1
            self._publish(enforced)               # beat Booster's referee message right away

    def _publish(self, data: str) -> None:
        try:
            m = self._msg_type()
            m.data = data
            self._pub.publish(m)
            self._last_pub = time.monotonic()
            self.published += 1
        except Exception as exc:
            _log.warning("Booster AI bridge publish failed: %s", exc)

    def stop(self) -> None:
        with self._lock:
            self._json = None
        if self._node is not None:
            for fn, h in ((self._node.destroy_subscription, self._sub), (self._node.destroy_publisher, self._pub)):
                try:
                    if h is not None:
                        fn(h)
                except Exception:
                    pass
        self._node = self._pub = self._sub = None
