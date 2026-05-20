"""Lightweight LeRobot-oriented episode writer.

This is intentionally minimal for the project restart. It writes JSON metadata
and JSONL events now, while keeping field names close to LeRobot conventions so
that a parquet/video exporter can be added later without changing control code.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .controller_state import ControllerState, RobotState, TeleopAction


@dataclass
class LeRobotSessionMetadata:
    task_prompt: str
    robot_type: str = "elfin5_pgea"
    teleop_backend: str = "openteach_controller"
    action_space: str = "delta_tcp_xyz_yaw_gripper"


class LeRobotDatasetWriter:
    def __init__(self, dataset_dir: str, metadata: LeRobotSessionMetadata) -> None:
        self.dataset_dir = Path(dataset_dir).expanduser().resolve()
        self.dataset_dir.mkdir(parents=True, exist_ok=True)
        self.metadata = metadata
        self.session_path = self.dataset_dir / "session.json"
        self.events_path = self.dataset_dir / "events.jsonl"
        self.session_path.write_text(json.dumps(asdict(metadata), indent=2), encoding="utf-8")

    def append(
        self,
        controller: ControllerState,
        robot: RobotState,
        action: TeleopAction,
    ) -> None:
        record: dict[str, Any] = {
            "timestamp": controller.stamp,
            "task": self.metadata.task_prompt,
            "observation": {
                "state": {
                    "joints": list(robot.joints),
                    "tcp_pose": {
                        "position": list(robot.tcp_pose.position),
                        "orientation": list(robot.tcp_pose.orientation),
                    },
                    "gripper_opening": robot.gripper_opening,
                }
            },
            "controller": {
                "position": list(controller.pose.position),
                "orientation": list(controller.pose.orientation),
                "buttons": controller.buttons,
                "axes": controller.axes,
            },
            "action": {
                "linear_velocity": list(action.linear_velocity),
                "angular_velocity": list(action.angular_velocity),
                "target_tcp_pose": None
                if action.target_tcp_pose is None
                else {
                    "position": list(action.target_tcp_pose.position),
                    "orientation": list(action.target_tcp_pose.orientation),
                },
                "gripper_closed": action.gripper_closed,
                "active": action.active,
                "reset_anchor": action.reset_anchor,
            },
        }
        with self.events_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
