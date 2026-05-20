"""PGEA gripper service adapter."""

from __future__ import annotations

from rclpy.node import Node
from std_srvs.srv import SetBool


class PGEAGripperAdapter:
    def __init__(self, node: Node, service_name: str) -> None:
        self.node = node
        self.service_name = service_name
        self.client = node.create_client(SetBool, service_name)
        self.last_command: bool | None = None

    def set_closed(self, closed: bool) -> None:
        self.last_command = bool(closed)
        if not self.client.service_is_ready():
            self.node.get_logger().warn(
                "PGEA gripper service %s is not ready; remembered requested state=%s."
                % (self.service_name, closed)
            )
            return
        request = SetBool.Request()
        request.data = bool(closed)
        self.client.call_async(request)
        self.node.get_logger().info("Requested PGEA gripper %s." % ("closed" if closed else "open"))
