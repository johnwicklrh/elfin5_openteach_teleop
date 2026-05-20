"""DROID-style relative controller for Quest controller teleoperation."""

from __future__ import annotations

from dataclasses import dataclass, field

from .controller_state import ControllerState, PoseState, RobotState, TeleopAction
from .math_utils import (
    apply_axis_map,
    clamp,
    deadband,
    quaternion_error_vector,
    quaternion_from_rpy,
    quaternion_multiply,
    relative_quaternion_euler,
)


@dataclass
class DroidRelativeConfig:
    deadman_button: str = "right_trigger"
    reset_anchor_button: str = "b"
    gripper_axis: str = "right_grip"
    gripper_close_threshold: float = 0.60
    gripper_open_threshold: float = 0.40
    position_gain: float = 2.4
    orientation_gain: float = 1.2
    max_linear_speed: float = 0.18
    max_angular_speed: float = 0.75
    command_filter_alpha: float = 0.55
    max_linear_accel: float = 0.80
    max_angular_accel: float = 3.0
    controller_translation_scale: float = 1.0
    pose_deadband: float = 0.006
    angular_deadband: float = 0.035
    linear_axes: tuple[int, int, int] = (0, 1, 2)
    linear_signs: tuple[float, float, float] = (1.0, 1.0, 1.0)
    angular_axes: tuple[int, int, int] = (0, 1, 2)
    angular_signs: tuple[float, float, float] = (0.0, 0.0, 1.0)
    workspace_clamp_enabled: bool = True
    workspace_min: tuple[float, float, float] = (0.12, -0.45, 0.10)
    workspace_max: tuple[float, float, float] = (0.75, 0.45, 0.85)


@dataclass
class DroidRelativeController:
    config: DroidRelativeConfig = field(default_factory=DroidRelativeConfig)
    controller_anchor: PoseState | None = None
    robot_anchor: PoseState | None = None
    was_active: bool = False
    reset_button_was_pressed: bool = False
    gripper_closed: bool = False
    filtered_linear: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    filtered_angular: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    last_stamp: float | None = None

    def step(self, controller: ControllerState, robot: RobotState) -> TeleopAction:
        active = controller.button(self.config.deadman_button)
        reset_pressed = controller.button(self.config.reset_anchor_button)
        reset_edge = reset_pressed and not self.reset_button_was_pressed
        self.reset_button_was_pressed = reset_pressed

        gripper_command = self._update_gripper(controller)

        if not active:
            self.was_active = False
            self._reset_filter(controller.stamp)
            return TeleopAction((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), None, gripper_command, False)

        if (not self.was_active) or reset_edge or self.controller_anchor is None or self.robot_anchor is None:
            self.controller_anchor = controller.pose
            self.robot_anchor = robot.tcp_pose
            self.was_active = True
            self._reset_filter(controller.stamp)
            return TeleopAction((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), robot.tcp_pose, gripper_command, True, True)

        target_pose = self._target_pose(controller.pose)
        linear_error = [
            deadband(target_pose.position[index] - robot.tcp_pose.position[index], self.config.pose_deadband)
            for index in range(3)
        ]
        angular_error = [
            deadband(value, self.config.angular_deadband)
            for value in quaternion_error_vector(robot.tcp_pose.orientation, target_pose.orientation)
        ]
        desired_linear = [clamp(value * self.config.position_gain, self.config.max_linear_speed) for value in linear_error]
        desired_angular = [clamp(value * self.config.orientation_gain, self.config.max_angular_speed) for value in angular_error]
        linear, angular = self._condition_command(desired_linear, desired_angular, controller.stamp)
        return TeleopAction(tuple(linear), tuple(angular), target_pose, gripper_command, True)

    def _target_pose(self, controller_pose: PoseState) -> PoseState:
        assert self.controller_anchor is not None
        assert self.robot_anchor is not None
        raw_delta = [
            (controller_pose.position[index] - self.controller_anchor.position[index])
            * self.config.controller_translation_scale
            for index in range(3)
        ]
        mapped_delta = apply_axis_map(raw_delta, self.config.linear_axes, self.config.linear_signs)
        target_position = [
            self.robot_anchor.position[index] + mapped_delta[index]
            for index in range(3)
        ]
        target_position = self._clamp_position(target_position)

        controller_delta_rpy = relative_quaternion_euler(self.controller_anchor.orientation, controller_pose.orientation)
        mapped_delta_rpy = apply_axis_map(controller_delta_rpy, self.config.angular_axes, self.config.angular_signs)
        delta_quaternion = quaternion_from_rpy(mapped_delta_rpy)
        target_orientation = quaternion_multiply(self.robot_anchor.orientation, delta_quaternion)
        return PoseState(tuple(target_position), target_orientation)

    def _clamp_position(self, position: list[float]) -> tuple[float, float, float]:
        if not self.config.workspace_clamp_enabled:
            return tuple(position)
        output = []
        for index, value in enumerate(position):
            lower = self.config.workspace_min[index]
            upper = self.config.workspace_max[index]
            if lower > upper:
                lower, upper = upper, lower
            output.append(max(lower, min(upper, value)))
        return tuple(output)

    def _condition_command(
        self,
        desired_linear: list[float],
        desired_angular: list[float],
        stamp: float,
    ) -> tuple[list[float], list[float]]:
        if self.last_stamp is None:
            dt = 1.0 / 70.0
        else:
            dt = max(1.0 / 120.0, min(stamp - self.last_stamp, 0.20))
        self.last_stamp = stamp
        alpha = max(0.0, min(1.0, self.config.command_filter_alpha))
        linear = [
            self.filtered_linear[index] + alpha * (desired_linear[index] - self.filtered_linear[index])
            for index in range(3)
        ]
        angular = [
            self.filtered_angular[index] + alpha * (desired_angular[index] - self.filtered_angular[index])
            for index in range(3)
        ]
        linear_step = abs(self.config.max_linear_accel) * dt
        angular_step = abs(self.config.max_angular_accel) * dt
        linear = [
            self.filtered_linear[index] + clamp(linear[index] - self.filtered_linear[index], linear_step)
            for index in range(3)
        ]
        angular = [
            self.filtered_angular[index] + clamp(angular[index] - self.filtered_angular[index], angular_step)
            for index in range(3)
        ]
        self.filtered_linear = linear
        self.filtered_angular = angular
        return linear, angular

    def _reset_filter(self, stamp: float) -> None:
        self.filtered_linear = [0.0, 0.0, 0.0]
        self.filtered_angular = [0.0, 0.0, 0.0]
        self.last_stamp = stamp

    def _update_gripper(self, controller: ControllerState) -> bool | None:
        value = controller.axis(self.config.gripper_axis, 0.0)
        if not self.gripper_closed and value >= self.config.gripper_close_threshold:
            self.gripper_closed = True
            return True
        if self.gripper_closed and value <= self.config.gripper_open_threshold:
            self.gripper_closed = False
            return False
        return None
