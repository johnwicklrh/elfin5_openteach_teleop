"""ROS topic adapter that normalizes Quest/OpenTeach-style controller input."""

from __future__ import annotations

import time
from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy

from .controller_state import ControllerState, PoseState


@dataclass
class QuestInputMapping:
    button_names: tuple[str, ...] = ("a", "b", "right_trigger", "right_grip", "right_stick")
    axis_names: tuple[str, ...] = ("thumb_x", "thumb_y", "right_trigger", "right_grip")


class QuestInputAdapter:
    """Convert pose + joy topics into a backend-agnostic ControllerState."""

    def __init__(self, mapping: QuestInputMapping | None = None) -> None:
        self.mapping = mapping or QuestInputMapping()
        self.latest_pose: PoseStamped | None = None
        self.latest_joy: Joy | None = None
        self.last_pose_time = 0.0
        self.last_joy_time = 0.0

    def update_pose(self, msg: PoseStamped) -> None:
        self.latest_pose = msg
        self.last_pose_time = time.monotonic()

    def update_joy(self, msg: Joy) -> None:
        self.latest_joy = msg
        self.last_joy_time = time.monotonic()

    def is_ready(self, now: float, stale_timeout: float) -> bool:
        if self.latest_pose is None or self.latest_joy is None:
            return False
        return now - self.last_pose_time <= stale_timeout and now - self.last_joy_time <= stale_timeout

    def to_state(self, stamp: float) -> ControllerState | None:
        if self.latest_pose is None or self.latest_joy is None:
            return None
        pose = self.latest_pose.pose
        buttons = {
            name: bool(self.latest_joy.buttons[index])
            for index, name in enumerate(self.mapping.button_names)
            if index < len(self.latest_joy.buttons)
        }
        axes = {
            name: float(self.latest_joy.axes[index])
            for index, name in enumerate(self.mapping.axis_names)
            if index < len(self.latest_joy.axes)
        }
        return ControllerState(
            stamp=stamp,
            pose=PoseState(
                position=(pose.position.x, pose.position.y, pose.position.z),
                orientation=(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            ),
            buttons=buttons,
            axes=axes,
        )
