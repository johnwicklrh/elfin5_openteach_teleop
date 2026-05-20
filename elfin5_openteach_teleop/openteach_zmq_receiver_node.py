"""Receive jmcoholich/openteach Quest3 controller packets and publish ROS input."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
import zmq
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .openteach_protocol import OpenTeachPacketError, parse_pause_packet, parse_remote_packet


class OpenTeachZmqReceiver(Node):
    """Thin OpenTeach-to-ROS input bridge.

    It keeps the mature OpenTeach Quest3 controller APK as the input frontend, while
    normalizing its ZMQ packets into the same ROS topics used by the Elfin5 adapter.
    """

    def __init__(self) -> None:
        super().__init__("openteach_zmq_receiver")
        self._declare_parameters()
        self.host = str(self.get_parameter("host").value)
        self.remote_port = int(self.get_parameter("remote_port").value)
        self.pause_port = int(self.get_parameter("pause_port").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.joy_topic = str(self.get_parameter("joy_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.stale_timeout = float(self.get_parameter("stale_timeout").value)

        self.zmq_context = zmq.Context()
        self.remote_socket = self._bind_pull_socket(self.remote_port, "remote pose")
        self.pause_socket = self._bind_pull_socket(self.pause_port, "pause/deadman")
        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.joy_pub = self.create_publisher(Joy, self.joy_topic, 10)

        self.latest_pose: list[float] | None = None
        self.raw_gripper_pressed = False
        self.latest_gripper_closed = False
        self.teleop_active = False
        self.previous_teleop_active = False
        self.reset_pulse_until = 0.0
        self.last_remote_time = 0.0
        self.last_pause_time = 0.0
        self.last_status_log = 0.0

        self.create_timer(1.0 / max(self.publish_rate, 1.0), self._tick)
        self.get_logger().info(
            "OpenTeach ZMQ receiver ready: remote=tcp://%s:%d pause=tcp://%s:%d -> pose=%s joy=%s"
            % (self.host, self.remote_port, self.host, self.pause_port, self.pose_topic, self.joy_topic)
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("remote_port", 8125)
        self.declare_parameter("pause_port", 8100)
        self.declare_parameter("pose_topic", "/quest/right_hand_pose")
        self.declare_parameter("joy_topic", "/quest/joy")
        self.declare_parameter("frame_id", "openteach_quest")
        self.declare_parameter("publish_rate", 70.0)
        self.declare_parameter("stale_timeout", 0.5)

    def _bind_pull_socket(self, port: int, label: str) -> zmq.Socket:
        socket = self.zmq_context.socket(zmq.PULL)
        socket.setsockopt(zmq.CONFLATE, 1)
        socket.bind("tcp://%s:%d" % (self.host, port))
        self.get_logger().info("Listening for OpenTeach %s packets on tcp://%s:%d" % (label, self.host, port))
        return socket

    def _tick(self) -> None:
        now = time.monotonic()
        self._drain_remote()
        self._drain_pause(now)
        if self.latest_pose is None:
            self._log_wait(now, "waiting for OpenTeach remote pose packets")
            return
        if now - self.last_remote_time > self.stale_timeout:
            self._publish_joy(now, active=False, reset=False)
            self._log_wait(now, "OpenTeach remote pose stream is stale")
            return
        self._publish_pose()
        self._publish_joy(
            now,
            active=self.teleop_active and now - self.last_pause_time <= max(self.stale_timeout, 1.0),
            reset=now < self.reset_pulse_until,
        )

    def _drain_remote(self) -> None:
        while True:
            try:
                packet = self.remote_socket.recv(flags=zmq.NOBLOCK)
            except zmq.Again:
                return
            try:
                self.latest_pose, raw_gripper_pressed = parse_remote_packet(packet)
                if raw_gripper_pressed and not self.raw_gripper_pressed:
                    self.latest_gripper_closed = not self.latest_gripper_closed
                self.raw_gripper_pressed = raw_gripper_pressed
                self.last_remote_time = time.monotonic()
            except (OpenTeachPacketError, ValueError) as exc:
                self.get_logger().warn("Ignored malformed OpenTeach remote packet: %s" % exc)

    def _drain_pause(self, now: float) -> None:
        while True:
            try:
                packet = self.pause_socket.recv(flags=zmq.NOBLOCK)
            except zmq.Again:
                return
            self.teleop_active = parse_pause_packet(packet)
            self.last_pause_time = now
            if self.teleop_active and not self.previous_teleop_active:
                self.reset_pulse_until = now + 0.20
                self.get_logger().info("OpenTeach teleop resumed; publishing reset-anchor pulse.")
            self.previous_teleop_active = self.teleop_active

    def _publish_pose(self) -> None:
        if self.latest_pose is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = self.latest_pose[0]
        msg.pose.position.y = self.latest_pose[1]
        msg.pose.position.z = self.latest_pose[2]
        msg.pose.orientation.x = self.latest_pose[3]
        msg.pose.orientation.y = self.latest_pose[4]
        msg.pose.orientation.z = self.latest_pose[5]
        msg.pose.orientation.w = self.latest_pose[6]
        self.pose_pub.publish(msg)

    def _publish_joy(self, now: float, active: bool, reset: bool) -> None:
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        # QuestInputAdapter default button order:
        # a, b/reset-anchor, right_trigger/deadman, right_grip, right_stick
        msg.buttons = [0, int(reset), int(active), int(self.latest_gripper_closed), 0]
        # QuestInputAdapter default axis order:
        # thumb_x, thumb_y, right_trigger, right_grip
        msg.axes = [0.0, 0.0, 1.0 if active else 0.0, 1.0 if self.latest_gripper_closed else 0.0]
        self.joy_pub.publish(msg)

    def _log_wait(self, now: float, reason: str) -> None:
        if now - self.last_status_log >= 1.0:
            self.last_status_log = now
            self.get_logger().warn("Waiting for OpenTeach input: %s." % reason)

    def destroy_node(self) -> bool:
        self.remote_socket.close(linger=0)
        self.pause_socket.close(linger=0)
        self.zmq_context.term()
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = OpenTeachZmqReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
