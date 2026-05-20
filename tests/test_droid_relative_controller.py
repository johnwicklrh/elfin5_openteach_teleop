import json
import math

from elfin5_openteach_teleop.controller_state import ControllerState, PoseState, RobotState
from elfin5_openteach_teleop.droid_relative_controller import DroidRelativeConfig, DroidRelativeController
from elfin5_openteach_teleop.lerobot_dataset_writer import LeRobotDatasetWriter, LeRobotSessionMetadata


def _controller_state(stamp, position, active=True, grip=0.0, reset=False):
    return ControllerState(
        stamp=stamp,
        pose=PoseState(position=position, orientation=(0.0, 0.0, 0.0, 1.0)),
        buttons={"right_trigger": active, "b": reset},
        axes={"right_grip": grip},
    )


def _robot_state(stamp, position=(0.4, 0.0, 0.3)):
    return RobotState(
        stamp=stamp,
        tcp_pose=PoseState(position=position, orientation=(0.0, 0.0, 0.0, 1.0)),
        joints=(0.0, 0.0, 1.57, 0.0, 1.57, 0.0),
    )


def test_first_deadman_press_resets_anchor_without_motion():
    controller = DroidRelativeController()
    action = controller.step(_controller_state(1.0, (0.0, 0.0, 0.0)), _robot_state(1.0))
    assert action.active
    assert action.reset_anchor
    assert action.linear_velocity == (0.0, 0.0, 0.0)


def test_relative_controller_outputs_motion_toward_target():
    config = DroidRelativeConfig(command_filter_alpha=1.0, max_linear_accel=100.0)
    controller = DroidRelativeController(config)
    controller.step(_controller_state(1.0, (0.0, 0.0, 0.0)), _robot_state(1.0))
    action = controller.step(_controller_state(1.1, (0.02, 0.0, 0.0)), _robot_state(1.1))
    assert action.active
    assert action.linear_velocity[0] > 0.0
    assert math.isclose(action.linear_velocity[1], 0.0, abs_tol=1e-9)
    assert math.isclose(action.linear_velocity[2], 0.0, abs_tol=1e-9)


def test_gripper_hysteresis_emits_only_edges():
    controller = DroidRelativeController()
    action = controller.step(_controller_state(1.0, (0.0, 0.0, 0.0), grip=0.7), _robot_state(1.0))
    assert action.gripper_closed is True
    action = controller.step(_controller_state(1.1, (0.0, 0.0, 0.0), grip=0.7), _robot_state(1.1))
    assert action.gripper_closed is None
    action = controller.step(_controller_state(1.2, (0.0, 0.0, 0.0), grip=0.2), _robot_state(1.2))
    assert action.gripper_closed is False


def test_lerobot_writer_creates_session_and_event(tmp_path):
    writer = LeRobotDatasetWriter(
        str(tmp_path),
        LeRobotSessionMetadata(task_prompt="pick up the red block"),
    )
    controller = DroidRelativeController()
    action = controller.step(_controller_state(1.0, (0.0, 0.0, 0.0)), _robot_state(1.0))
    writer.append(_controller_state(1.0, (0.0, 0.0, 0.0)), _robot_state(1.0), action)
    assert (tmp_path / "session.json").exists()
    event = json.loads((tmp_path / "events.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert event["task"] == "pick up the red block"
    assert "observation" in event
    assert "action" in event
