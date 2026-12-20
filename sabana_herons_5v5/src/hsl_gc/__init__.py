"""Official HSL GameController support (see gamecontroller.md).

protocol.py  wire format (RoboCupGameControlData v20/v19, ReturnData v4) and mapping to the
             framework's GameControlState.
receiver.py  UDP listener used by the agent + MatchReporter (score / state log lines).
"""

from .protocol import ControlPacket, PacketError, build_control, build_status, describe, parse_control, parse_status
from .receiver import HslGameController, MatchReporter

__all__ = [
    "ControlPacket", "PacketError", "build_control", "build_status", "describe", "parse_control", "parse_status",
    "HslGameController", "MatchReporter",
]
