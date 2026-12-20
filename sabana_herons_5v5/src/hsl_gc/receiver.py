"""Official-GameController input for the agent, plus a referee-agnostic match log.

`HslGameController` runs a daemon thread with a UDP socket on port 3838 inside the virtual
robot container. Booster Studio's "game control relay" forwards every datagram sent to
127.0.0.1:3838 on the host into that port, and tools/gc_forwarder.py puts the official
GameController's broadcast there. Each play() frame calls `apply(context)`, which swaps
`context.game` for the HSL state while packets are fresh (GC_SOURCE "auto"/"hsl").

Everything is best effort: if the port cannot be bound, the agent keeps playing with
Booster's simulator referee and logs why.
"""

from __future__ import annotations

import dataclasses
import logging
import socket
import threading
import time
from typing import Optional

from . import protocol

_log = logging.getLogger(__name__)


class HslGameController:
    def __init__(self, *, source: str = "auto", hsl_team_number: int = 49, udp_port: int = protocol.DATA_PORT,
                 timeout: float = 2.0, send_status: bool = True, status_host: str = "host.docker.internal",
                 status_port: int = 39390, status_hz: float = 1.0, show_opponent: bool = True,
                 drive_opponent: bool = True) -> None:
        if source not in ("auto", "booster", "hsl"):
            _log.warning("unknown GC source %r, using 'auto'", source)
            source = "auto"
        self.source = source
        self.hsl_team_number = hsl_team_number
        self.udp_port = udp_port
        self.timeout = timeout
        self.send_status = send_status
        self.status_addr = (status_host, status_port)
        self.status_period = 1.0 / max(0.1, status_hz)
        self.show_opponent = show_opponent       # report Booster's AI robots to the GameController
        self.drive_opponent = drive_opponent     # make Booster's AI obey the GameController (booster_bridge)
        self._lock = threading.Lock()
        self._packet: Optional[protocol.ControlPacket] = None
        self._packet_at = 0.0
        self._sender: Optional[tuple] = None
        self._sock: Optional[socket.socket] = None
        self._tx: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._last_status_by_team: dict = {}
        self._status_errors = 0
        self._warned_other_game = False
        self.active = False            # True while the HSL state is the one in use
        self.packets = 0
        self.rejected = 0

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> bool:
        if self.source == "booster" or self._thread is not None:
            return self._thread is not None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            s.bind(("", self.udp_port))
            s.settimeout(0.5)
        except OSError as exc:
            _log.warning("HSL GameController: cannot listen on UDP %d (%s); using Booster's referee only",
                         self.udp_port, exc)
            return False
        self._sock = s
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.status_addr = (_resolve_host(self.status_addr[0]), self.status_addr[1])
        self._thread = threading.Thread(target=self._run, name="hsl-gc", daemon=True)
        self._thread.start()
        _log.info("HSL GameController: listening on UDP %d (source=%s, our HSL team=%d, status -> %s:%d)",
                  self.udp_port, self.source, self.hsl_team_number, *self.status_addr)
        return True

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        for s in (self._sock, self._tx):
            if s is not None:
                s.close()
        self._thread = self._sock = self._tx = None

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                pkt = protocol.parse_control(data)
            except protocol.PacketError as exc:
                self.rejected += 1
                if self.rejected in (1, 100):
                    _log.warning("HSL GameController: ignored packet from %s: %s", addr[0], exc)
                continue
            if pkt.team(self.hsl_team_number) is None:
                if not self._warned_other_game:
                    _log.warning("HSL GameController: packet from %s has teams %d/%d, not our team %d; ignored "
                                 "(pick SABANA HERONS (49) in the GameController launcher)", addr[0],
                                 pkt.teams[0].team_number, pkt.teams[1].team_number, self.hsl_team_number)
                    self._warned_other_game = True
                continue
            with self._lock:
                first = self._packet is None
                self._packet, self._packet_at, self._sender = pkt, time.monotonic(), addr
                self.packets += 1
            if first:
                _log.info("HSL GameController: first packet from %s: %s", addr[0], protocol.describe(pkt))

    # ------------------------------------------------------------------ per frame
    def latest(self) -> tuple[Optional[protocol.ControlPacket], float]:
        with self._lock:
            return self._packet, self._packet_at

    def apply(self, context, hsl_team_number: Optional[int] = None):
        """Return `context` with `game` taken from the HSL GameController when it is in charge.

        `hsl_team_number` overrides the team this context belongs to (the 5v5 project runs both
        teams in one process: team 1 = HSL_TEAM_NUMBER, team 2 = the GameController's other team).
        """
        if self.source == "booster":
            return context
        number = self.hsl_team_number if hsl_team_number is None else hsl_team_number
        pkt, at = self.latest()
        fresh = pkt is not None and (time.monotonic() - at) <= self.timeout
        if fresh:
            game = protocol.to_game_control_state(pkt, number, context.team_id, at)
        else:
            game = None
        was = self.active
        self.active = game is not None
        if self.active != was:
            _log.info("Referee in charge: %s", "official HSL GameController" if self.active else
                      ("Booster simulator referee" if self.source == "auto" else "none (waiting for HSL packets)"))
        if self.active:
            return dataclasses.replace(context, game=game)
        if self.source == "hsl":
            return dataclasses.replace(context, game=None)   # strategy treats None as STOPPED
        return context

    def maybe_send_status(self, context, players, hsl_team_number: Optional[int] = None) -> None:
        """RoboCupGameControlReturnData for each of our robots at GC_STATUS_HZ."""
        if not (self.send_status and self.active and self._tx is not None):
            return
        number = self.hsl_team_number if hsl_team_number is None else hsl_team_number
        now = time.monotonic()
        last = self._last_status_by_team.get(number, 0.0)
        if now - last < self.status_period:
            return
        self._last_status_by_team[number] = now
        for p in players:
            self._send(protocol.status_for_player(p, context, number, context.now))
        if self.show_opponent:
            pkt, _ = self.latest()
            other = next((t.team_number for t in pkt.teams if t.team_number != number), None) if pkt else None
            if other is not None:
                for robot in context.opponents.values():
                    self._send(protocol.status_for_opponent(robot, context, other, context.now))

    def _send(self, data: Optional[bytes]) -> None:
        if data is None:
            return
        try:
            self._tx.sendto(data, self.status_addr)
        except OSError as exc:
            self._status_errors += 1
            if self._status_errors in (1, 100):
                _log.warning("HSL GameController: status to %s:%d failed: %s", *self.status_addr, exc)


def _resolve_host(host: str) -> str:
    """host.docker.internal exists on Docker Desktop (macOS/Windows) but not on plain Docker Engine
    (Linux); there the container's default gateway is the host."""
    try:
        return socket.gethostbyname(host)
    except OSError:
        pass
    try:
        with open("/proc/net/route") as f:
            for line in f.readlines()[1:]:
                fields = line.split()
                if fields[1] == "00000000" and int(fields[3], 16) & 2:
                    gw = socket.inet_ntoa(int(fields[2], 16).to_bytes(4, "little"))
                    _log.info("HSL GameController: %s not resolvable, sending status to gateway %s", host, gw)
                    return gw
    except (OSError, ValueError, IndexError):
        pass
    return host


class MatchReporter:
    """Logs referee changes and goals in one line, whichever referee is in charge.

    Agent Runtime output then reads like:
      MATCH PLAYING/CORNER_KICK kick=2 | SabanaHerons 1 - 1 BoosterAI | 351s left [booster]
      GOAL! SabanaHerons 2 - 1 BoosterAI
    """

    def __init__(self, team_name: str, opponent_name: str) -> None:
        self.team_name = team_name
        self.opponent_name = opponent_name
        self._last_key = None
        self._last_score = None

    def update(self, context, referee: str) -> None:
        g = context.game
        if g is None:
            key = ("none", referee)
            if key != self._last_key:
                _log.info("MATCH no referee data [%s]", referee)
                self._last_key = key
            return
        ours = g.get_team_state(context.team_id)
        theirs = next((t for t in g.teams if t.team_number != context.team_id), None)
        score = (ours.score if ours else 0, theirs.score if theirs else 0)
        sp = "" if g.set_play.value == "NONE" else "/" + g.set_play.value
        key = (g.state.value, sp, g.stopped, g.kicking_team, g.first_half, referee)
        line = (f"{self.team_name} {score[0]} - {score[1]} {self.opponent_name}")
        if self._last_score is not None and score != self._last_score:
            who = self.team_name if score[0] > self._last_score[0] else self.opponent_name
            _log.info("GOAL! %s scores: %s", who, line)
        if key != self._last_key:
            _log.info("MATCH %s%s%s kick=%s half=%d | %s | %ds left [%s]", g.state.value, sp,
                      " STOPPED" if g.stopped else "", g.kicking_team, 1 if g.first_half else 2, line,
                      g.secs_remaining, referee)
        self._last_key, self._last_score = key, score
