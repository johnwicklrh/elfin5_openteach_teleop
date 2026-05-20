"""Normalized Quest controller state shared across input backends."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class PoseState:
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class ControllerState:
    stamp: float
    pose: PoseState
    buttons: dict[str, bool] = field(default_factory=dict)
    axes: dict[str, float] = field(default_factory=dict)

    def button(self, name: str) -> bool:
        return bool(self.buttons.get(name, False))

    def axis(self, name: str, default: float = 0.0) -> float:
        return float(self.axes.get(name, default))


@dataclass(frozen=True)
class RobotState:
    stamp: float
    tcp_pose: PoseState
    joints: tuple[float, ...] = ()
    gripper_opening: float | None = None


@dataclass(frozen=True)
class TeleopAction:
    linear_velocity: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]
    target_tcp_pose: PoseState | None
    gripper_closed: bool | None = None
    active: bool = False
    reset_anchor: bool = False
