"""Small math helpers shared by teleop, sim, and tests."""

from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np


def clamp(value: float, limit: float) -> float:
    limit = abs(float(limit))
    if limit <= 0.0:
        return 0.0
    return max(-limit, min(limit, float(value)))


def apply_axis_map(values: Sequence[float], axes: Sequence[int], signs: Sequence[float]) -> list[float]:
    output: list[float] = []
    for axis, sign in zip(axes, signs):
        if axis < 0 or axis >= len(values):
            output.append(0.0)
        else:
            output.append(float(sign) * float(values[axis]))
    return output


def normalize_quaternion(x: float, y: float, z: float, w: float) -> tuple[float, float, float, float]:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return x / norm, y / norm, z / norm, w / norm


def quaternion_conjugate(x: float, y: float, z: float, w: float) -> tuple[float, float, float, float]:
    return -x, -y, -z, w


def quaternion_multiply(
    left: Sequence[float],
    right: Sequence[float],
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    x = lw * rx + lx * rw + ly * rz - lz * ry
    y = lw * ry - lx * rz + ly * rw + lz * rx
    z = lw * rz + lx * ry - ly * rx + lz * rw
    w = lw * rw - lx * rx - ly * ry - lz * rz
    return normalize_quaternion(float(x), float(y), float(z), float(w))


def quaternion_to_euler(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def quaternion_from_matrix(matrix: np.ndarray) -> tuple[float, float, float, float]:
    rotation = matrix[:3, :3]
    trace = float(rotation[0, 0] + rotation[1, 1] + rotation[2, 2])
    if trace > 0.0:
        scale = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / scale
        x = (rotation[2, 1] - rotation[1, 2]) * scale
        y = (rotation[0, 2] - rotation[2, 0]) * scale
        z = (rotation[1, 0] - rotation[0, 1]) * scale
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2])
        w = (rotation[2, 1] - rotation[1, 2]) / scale
        x = 0.25 * scale
        y = (rotation[0, 1] + rotation[1, 0]) / scale
        z = (rotation[0, 2] + rotation[2, 0]) / scale
    elif rotation[1, 1] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2])
        w = (rotation[0, 2] - rotation[2, 0]) / scale
        x = (rotation[0, 1] + rotation[1, 0]) / scale
        y = 0.25 * scale
        z = (rotation[1, 2] + rotation[2, 1]) / scale
    else:
        scale = 2.0 * math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1])
        w = (rotation[1, 0] - rotation[0, 1]) / scale
        x = (rotation[0, 2] + rotation[2, 0]) / scale
        y = (rotation[1, 2] + rotation[2, 1]) / scale
        z = 0.25 * scale
    return normalize_quaternion(float(x), float(y), float(z), float(w))


def quaternion_from_rpy(rpy: Sequence[float]) -> tuple[float, float, float, float]:
    roll, pitch, yaw = rpy
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return normalize_quaternion(float(x), float(y), float(z), float(w))


def relative_quaternion_euler(
    anchor: Sequence[float],
    current: Sequence[float],
) -> tuple[float, float, float]:
    anchor_inv = quaternion_conjugate(*normalize_quaternion(*anchor))
    current_norm = normalize_quaternion(*current)
    relative = quaternion_multiply(anchor_inv, current_norm)
    return quaternion_to_euler(*relative)


def quaternion_error_vector(
    current: Sequence[float],
    target: Sequence[float],
) -> tuple[float, float, float]:
    current_inv = quaternion_conjugate(*normalize_quaternion(*current))
    target_norm = normalize_quaternion(*target)
    x, y, z, w = quaternion_multiply(target_norm, current_inv)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    angle = 2.0 * math.atan2(math.sqrt(x * x + y * y + z * z), max(min(w, 1.0), -1.0))
    if angle > math.pi:
        angle -= 2.0 * math.pi
    axis_norm = math.sqrt(x * x + y * y + z * z)
    if axis_norm <= 1e-9:
        return 0.0, 0.0, 0.0
    scale = angle / axis_norm
    return x * scale, y * scale, z * scale


def deadband(value: float, threshold: float) -> float:
    if abs(value) <= threshold:
        return 0.0
    return value - threshold if value > 0.0 else value + threshold


def shortest_angle_delta(current: float, previous: float) -> float:
    return (current - previous + math.pi) % (2.0 * math.pi) - math.pi


def as_float_tuple(value: object, default: Iterable[float]) -> tuple[float, ...]:
    if isinstance(value, (tuple, list)):
        return tuple(float(v) for v in value)
    return tuple(default)
