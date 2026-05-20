"""Pure Python helpers for the jmcoholich/openteach Quest3 ZMQ protocol."""

from __future__ import annotations

import math


class OpenTeachPacketError(ValueError):
    """Raised when a Quest/OpenTeach controller packet cannot be parsed."""


def parse_remote_packet(packet: bytes | str) -> tuple[list[float], bool]:
    """Parse OpenTeach controller remote packet.

    jmcoholich/openteach sends:
    typemarker|x,y,z|qx,qy,qz,qw|gripper|offset_forward|offset_right|offset_up
    """

    text = packet.decode("utf-8", errors="replace").strip() if isinstance(packet, bytes) else packet.strip()
    parts = text.split("|")
    if len(parts) < 4:
        raise OpenTeachPacketError("expected at least 4 pipe-separated fields")
    position = _parse_float_list(parts[1], 3, "position")
    quat = _normalize_quaternion(_parse_float_list(parts[2], 4, "quaternion"))
    gripper = parts[3].strip().lower() in {"true", "1", "closed", "close"}
    return position + quat, gripper


def parse_pause_packet(packet: bytes | str) -> bool:
    """Return True when OpenTeach says teleop should actively control the robot."""

    text = packet.decode("utf-8", errors="replace").strip() if isinstance(packet, bytes) else packet.strip()
    return text.lower() not in {"low", "stop", "pause", "paused", "false", "0"}


def _parse_float_list(text: str, expected: int, label: str) -> list[float]:
    values = [float(value) for value in text.split(",") if value != ""]
    if len(values) != expected:
        raise OpenTeachPacketError("%s expected %d values, got %d" % (label, expected, len(values)))
    return values


def _normalize_quaternion(quat: list[float]) -> list[float]:
    norm = math.sqrt(sum(value * value for value in quat))
    if norm <= 1e-9:
        return [0.0, 0.0, 0.0, 1.0]
    return [value / norm for value in quat]
