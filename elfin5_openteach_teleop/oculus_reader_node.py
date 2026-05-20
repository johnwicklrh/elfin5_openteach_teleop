"""USB/ADB OculusReader input node for the clean OpenTeach-style stack.

This node is intentionally only an input backend. It publishes normalized Quest
controller topics consumed by teleop_node and does not command the robot.
"""

from __future__ import annotations

import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy

from oculus_reader import OculusReader

from .math_utils import as_float_tuple, quaternion_from_matrix, quaternion_to_euler, shortest_angle_delta


class OculusReaderNode(Node):
    def __init__(self) -> None:
        super().__init__("oculus_reader_node")
        self.declare_parameter("hand", "r")
        self.declare_parameter("publish_rate", 70.0)
        self.declare_parameter("pose_topic", "/quest/right_hand_pose")
        self.declare_parameter("twist_topic", "/quest/right_hand_twist")
        self.declare_parameter("joy_topic", "/quest/joy")
        self.declare_parameter("frame_id", "quest_world")
        self.declare_parameter("jump_reject_distance", 0.12)

        self.hand = str(self.get_parameter("hand").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.jump_reject_distance = float(self.get_parameter("jump_reject_distance").value)
        rate = float(self.get_parameter("publish_rate").value)

        self.pose_pub = self.create_publisher(PoseStamped, str(self.get_parameter("pose_topic").value), 10)
        self.twist_pub = self.create_publisher(Twist, str(self.get_parameter("twist_topic").value), 10)
        self.joy_pub = self.create_publisher(Joy, str(self.get_parameter("joy_topic").value), 10)

        self.reader: Optional[OculusReader] = None
        self.last_position: Optional[np.ndarray] = None
        self.last_rpy: Optional[tuple[float, float, float]] = None
        self.last_time: Optional[float] = None
        self.last_read_error_log_time = 0.0
        self.last_jump_log_time = 0.0
        self.logged_first = False

        self.get_logger().info("Starting OculusReader over USB/ADB. Put on the headset and allow USB debugging.")
        self.reader = OculusReader()
        self.timer = self.create_timer(1.0 / max(rate, 1.0), self._tick)
        self.get_logger().info(
            "OculusReader ready: pose=%s twist=%s joy=%s hand=%s."
            % (
                self.get_parameter("pose_topic").value,
                self.get_parameter("twist_topic").value,
                self.get_parameter("joy_topic").value,
                self.hand,
            )
        )

    def _tick(self) -> None:
        if self.reader is None:
            return
        now = time.monotonic()
        try:
            transforms, buttons = self.reader.get_transformations_and_buttons()
        except Exception as exc:
            if now - self.last_read_error_log_time >= 2.0:
                self.last_read_error_log_time = now
                self.get_logger().warn("OculusReader read failed: %s" % exc)
            return
        if not transforms or self.hand not in transforms:
            return

        now_msg = self.get_clock().now().to_msg()
        matrix = np.array(transforms[self.hand], dtype=float)
        if matrix.shape != (4, 4):
            return

        position = matrix[:3, 3].copy()
        if self.last_position is not None:
            jump = float(np.linalg.norm(position - self.last_position))
            if jump > self.jump_reject_distance:
                if now - self.last_jump_log_time >= 2.0:
                    self.last_jump_log_time = now
                    self.get_logger().warn("Rejected Oculus pose jump %.3f m." % jump)
                self.last_position = position
                self.last_time = now
                return

        qx, qy, qz, qw = quaternion_from_matrix(matrix)
        rpy = quaternion_to_euler(qx, qy, qz, qw)

        pose = PoseStamped()
        pose.header.stamp = now_msg
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = float(position[0])
        pose.pose.position.y = float(position[1])
        pose.pose.position.z = float(position[2])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.pose_pub.publish(pose)

        twist = Twist()
        if self.last_position is not None and self.last_time is not None and self.last_rpy is not None:
            dt = max(now - self.last_time, 1e-3)
            velocity = (position - self.last_position) / dt
            twist.linear.x = float(velocity[0])
            twist.linear.y = float(velocity[1])
            twist.linear.z = float(velocity[2])
            twist.angular.x = float(shortest_angle_delta(rpy[0], self.last_rpy[0]) / dt)
            twist.angular.y = float(shortest_angle_delta(rpy[1], self.last_rpy[1]) / dt)
            twist.angular.z = float(shortest_angle_delta(rpy[2], self.last_rpy[2]) / dt)
        self.twist_pub.publish(twist)

        joy = self._buttons_to_joy(buttons or {})
        joy.header.stamp = now_msg
        joy.header.frame_id = self.frame_id
        self.joy_pub.publish(joy)

        self.last_position = position
        self.last_rpy = rpy
        self.last_time = now

        if not self.logged_first:
            self.logged_first = True
            self.get_logger().info("Publishing Quest USB data. buttons=%s axes=%s" % (joy.buttons, joy.axes))

    def _buttons_to_joy(self, buttons: dict) -> Joy:
        right_js = as_float_tuple(buttons.get("rightJS"), (0.0, 0.0))
        right_trig = self._button_float(buttons, "rightTrig")
        right_grip = self._button_float(buttons, "rightGrip")

        msg = Joy()
        msg.buttons = [
            int(bool(buttons.get("A", False))),
            int(bool(buttons.get("B", False))),
            int(right_trig > 0.5),
            int(right_grip > 0.5),
            int(bool(buttons.get("RJ", False))),
        ]
        msg.axes = [
            float(right_js[0]) if len(right_js) > 0 else 0.0,
            float(right_js[1]) if len(right_js) > 1 else 0.0,
            float(right_trig),
            float(right_grip),
        ]
        return msg

    @staticmethod
    def _button_float(buttons: dict, key: str) -> float:
        value = buttons.get(key, 0.0)
        if isinstance(value, (tuple, list, np.ndarray)):
            return float(value[0]) if len(value) else 0.0
        return float(value or 0.0)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = OculusReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
