"""Elfin5 ROS 2 robot adapter for MoveIt Servo teleoperation."""

from __future__ import annotations

import time

from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .controller_state import PoseState, RobotState


class Elfin5RobotAdapter:
    def __init__(
        self,
        node: Node,
        planning_frame: str,
        end_link: str,
        servo_twist_topic: str,
        joint_state_topic: str,
        start_servo_service: str,
        unpause_servo_service: str,
    ) -> None:
        self.node = node
        self.planning_frame = planning_frame
        self.end_link = end_link
        self.twist_pub = node.create_publisher(TwistStamped, servo_twist_topic, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.latest_joint_state: JointState | None = None
        self.last_tf_warn_time = 0.0
        node.create_subscription(JointState, joint_state_topic, self._joint_state_cb, 10)
        self.start_client = node.create_client(Trigger, start_servo_service)
        self.unpause_client = node.create_client(Trigger, unpause_servo_service)
        self._start_requested = False
        self._unpause_requested = False

    def tick_servo_lifecycle(self) -> None:
        if not self._start_requested and self.start_client.service_is_ready():
            self._start_requested = True
            self.start_client.call_async(Trigger.Request()).add_done_callback(
                lambda future: self._log_trigger_result("start_servo", future)
            )
        if self._start_requested and not self._unpause_requested and self.unpause_client.service_is_ready():
            self._unpause_requested = True
            self.unpause_client.call_async(Trigger.Request()).add_done_callback(
                lambda future: self._log_trigger_result("unpause_servo", future)
            )

    def read_state(self, stamp: float) -> RobotState | None:
        try:
            transform = self.tf_buffer.lookup_transform(self.planning_frame, self.end_link, Time())
        except TransformException as exc:
            now = time.monotonic()
            if now - self.last_tf_warn_time >= 1.0:
                self.last_tf_warn_time = now
                self.node.get_logger().warn(
                    "Failed to read TCP TF %s -> %s: %s" % (self.planning_frame, self.end_link, exc)
                )
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        joints: tuple[float, ...] = ()
        if self.latest_joint_state is not None:
            joints = tuple(float(v) for v in self.latest_joint_state.position)
        return RobotState(
            stamp=stamp,
            tcp_pose=PoseState(
                position=(translation.x, translation.y, translation.z),
                orientation=(rotation.x, rotation.y, rotation.z, rotation.w),
            ),
            joints=joints,
        )

    def publish_twist(
        self,
        linear: tuple[float, float, float],
        angular: tuple[float, float, float],
    ) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.planning_frame
        msg.twist.linear.x = linear[0]
        msg.twist.linear.y = linear[1]
        msg.twist.linear.z = linear[2]
        msg.twist.angular.x = angular[0]
        msg.twist.angular.y = angular[1]
        msg.twist.angular.z = angular[2]
        self.twist_pub.publish(msg)

    def publish_zero(self) -> None:
        self.publish_twist((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    def _joint_state_cb(self, msg: JointState) -> None:
        self.latest_joint_state = msg

    def _log_trigger_result(self, name: str, future) -> None:
        try:
            response = future.result()
            self.node.get_logger().info("%s response: success=%s message=%r" % (name, response.success, response.message))
        except Exception as exc:
            self.node.get_logger().warn("%s request failed: %s" % (name, exc))
