"""Thin topic normalizer for OpenTeach/Quest backends.

The first project version keeps this node intentionally simple: it republishes a
PoseStamped + Joy pair onto the normalized topics consumed by teleop_node. Later
we can add concrete OpenTeach or Quest2ROS2 message decoders here without
touching the Elfin5 control core.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy


class QuestInputAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__("quest_input_adapter")
        self.declare_parameter("input_pose_topic", "/openteach/right_controller_pose")
        self.declare_parameter("input_joy_topic", "/openteach/right_controller_joy")
        self.declare_parameter("output_pose_topic", "/quest/right_hand_pose")
        self.declare_parameter("output_joy_topic", "/quest/joy")
        self.pose_pub = self.create_publisher(PoseStamped, str(self.get_parameter("output_pose_topic").value), 10)
        self.joy_pub = self.create_publisher(Joy, str(self.get_parameter("output_joy_topic").value), 10)
        self.create_subscription(PoseStamped, str(self.get_parameter("input_pose_topic").value), self.pose_pub.publish, 10)
        self.create_subscription(Joy, str(self.get_parameter("input_joy_topic").value), self.joy_pub.publish, 10)
        self.get_logger().info(
            "Quest input adapter ready: %s + %s -> %s + %s"
            % (
                self.get_parameter("input_pose_topic").value,
                self.get_parameter("input_joy_topic").value,
                self.get_parameter("output_pose_topic").value,
                self.get_parameter("output_joy_topic").value,
            )
        )


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = QuestInputAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
