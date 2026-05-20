"""Main Elfin5 Quest3 teleop node."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .droid_relative_controller import DroidRelativeConfig, DroidRelativeController
from .elfin5_robot_adapter import Elfin5RobotAdapter
from .lerobot_dataset_writer import LeRobotDatasetWriter, LeRobotSessionMetadata
from .pgea_gripper_adapter import PGEAGripperAdapter
from .quest_input_adapter import QuestInputAdapter


class Elfin5OpenTeachTeleop(Node):
    def __init__(self) -> None:
        super().__init__("elfin5_openteach_teleop")
        self._declare_parameters()

        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout").value)
        self.record_enabled = bool(self.get_parameter("record_enabled").value)
        self.record_only_active = bool(self.get_parameter("record_only_active").value)
        self.last_hold_log_time = 0.0

        self.input_adapter = QuestInputAdapter()
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter("controller_pose_topic").value),
            self.input_adapter.update_pose,
            10,
        )
        self.create_subscription(
            Joy,
            str(self.get_parameter("controller_joy_topic").value),
            self.input_adapter.update_joy,
            10,
        )

        config = DroidRelativeConfig(
            deadman_button=str(self.get_parameter("deadman_button").value),
            reset_anchor_button=str(self.get_parameter("reset_anchor_button").value),
            gripper_axis=str(self.get_parameter("gripper_axis").value),
            position_gain=float(self.get_parameter("position_gain").value),
            orientation_gain=float(self.get_parameter("orientation_gain").value),
            max_linear_speed=float(self.get_parameter("max_linear_speed").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
            command_filter_alpha=float(self.get_parameter("command_filter_alpha").value),
            max_linear_accel=float(self.get_parameter("max_linear_accel").value),
            max_angular_accel=float(self.get_parameter("max_angular_accel").value),
            controller_translation_scale=float(self.get_parameter("controller_translation_scale").value),
            pose_deadband=float(self.get_parameter("pose_deadband").value),
            angular_deadband=float(self.get_parameter("angular_deadband").value),
            linear_axes=tuple(int(v) for v in self.get_parameter("linear_axes").value),
            linear_signs=tuple(float(v) for v in self.get_parameter("linear_signs").value),
            angular_axes=tuple(int(v) for v in self.get_parameter("angular_axes").value),
            angular_signs=tuple(float(v) for v in self.get_parameter("angular_signs").value),
            workspace_clamp_enabled=bool(self.get_parameter("workspace_clamp_enabled").value),
            workspace_min=tuple(float(v) for v in self.get_parameter("workspace_min").value),
            workspace_max=tuple(float(v) for v in self.get_parameter("workspace_max").value),
        )
        self.controller = DroidRelativeController(config)
        self.robot = Elfin5RobotAdapter(
            node=self,
            planning_frame=str(self.get_parameter("planning_frame").value),
            end_link=str(self.get_parameter("end_link").value),
            servo_twist_topic=str(self.get_parameter("servo_twist_topic").value),
            joint_state_topic=str(self.get_parameter("joint_state_topic").value),
            start_servo_service=str(self.get_parameter("start_servo_service").value),
            unpause_servo_service=str(self.get_parameter("unpause_servo_service").value),
        )
        self.gripper = PGEAGripperAdapter(self, str(self.get_parameter("gripper_service").value))
        self.writer = None
        if self.record_enabled:
            self.writer = LeRobotDatasetWriter(
                str(self.get_parameter("dataset_dir").value),
                LeRobotSessionMetadata(task_prompt=str(self.get_parameter("task_prompt").value)),
            )

        self.create_timer(0.5, self.robot.tick_servo_lifecycle)
        self.create_timer(1.0 / max(self.publish_rate, 1.0), self._tick)
        self.get_logger().info(
            "Elfin5 OpenTeach teleop ready: pose=%s joy=%s servo=%s dataset=%s"
            % (
                self.get_parameter("controller_pose_topic").value,
                self.get_parameter("controller_joy_topic").value,
                self.get_parameter("servo_twist_topic").value,
                self.get_parameter("dataset_dir").value,
            )
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("controller_pose_topic", "/quest/right_hand_pose")
        self.declare_parameter("controller_joy_topic", "/quest/joy")
        self.declare_parameter("planning_frame", "elfin_base_link")
        self.declare_parameter("end_link", "pgea_tcp_link")
        self.declare_parameter("servo_twist_topic", "/elfin_servo_node/delta_twist_cmds")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("start_servo_service", "/elfin_servo_node/start_servo")
        self.declare_parameter("unpause_servo_service", "/elfin_servo_node/unpause_servo")
        self.declare_parameter("gripper_service", "/pgea_gripper/set_closed")
        self.declare_parameter("publish_rate", 70.0)
        self.declare_parameter("stale_timeout", 0.35)
        self.declare_parameter("deadman_button", "right_trigger")
        self.declare_parameter("reset_anchor_button", "b")
        self.declare_parameter("gripper_axis", "right_grip")
        self.declare_parameter("position_gain", 2.4)
        self.declare_parameter("orientation_gain", 1.2)
        self.declare_parameter("max_linear_speed", 0.18)
        self.declare_parameter("max_angular_speed", 0.75)
        self.declare_parameter("command_filter_alpha", 0.55)
        self.declare_parameter("max_linear_accel", 0.80)
        self.declare_parameter("max_angular_accel", 3.00)
        self.declare_parameter("controller_translation_scale", 1.0)
        self.declare_parameter("pose_deadband", 0.006)
        self.declare_parameter("angular_deadband", 0.035)
        self.declare_parameter("linear_axes", [0, 1, 2])
        self.declare_parameter("linear_signs", [1.0, 1.0, 1.0])
        self.declare_parameter("angular_axes", [0, 1, 2])
        self.declare_parameter("angular_signs", [0.0, 0.0, 1.0])
        self.declare_parameter("workspace_clamp_enabled", True)
        self.declare_parameter("workspace_min", [0.12, -0.45, 0.10])
        self.declare_parameter("workspace_max", [0.75, 0.45, 0.85])
        self.declare_parameter("record_enabled", True)
        self.declare_parameter("record_only_active", True)
        self.declare_parameter("dataset_dir", "openteach_lerobot_dataset")
        self.declare_parameter("task_prompt", "pick up the target object")

    def _tick(self) -> None:
        now = time.monotonic()
        if not self.input_adapter.is_ready(now, self.stale_timeout):
            self.robot.publish_zero()
            self._log_hold(now, "waiting for fresh Quest controller pose/joy")
            return
        controller_state = self.input_adapter.to_state(now)
        if controller_state is None:
            self.robot.publish_zero()
            return
        robot_state = self.robot.read_state(now)
        if robot_state is None:
            self.robot.publish_zero()
            return
        action = self.controller.step(controller_state, robot_state)
        self.robot.publish_twist(action.linear_velocity, action.angular_velocity)
        if action.gripper_closed is not None:
            self.gripper.set_closed(action.gripper_closed)
        if self.writer is not None and (action.active or not self.record_only_active):
            self.writer.append(controller_state, robot_state, action)

    def _log_hold(self, now: float, reason: str) -> None:
        if now - self.last_hold_log_time >= 1.0:
            self.last_hold_log_time = now
            self.get_logger().warn("Holding teleop: %s." % reason)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = Elfin5OpenTeachTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
