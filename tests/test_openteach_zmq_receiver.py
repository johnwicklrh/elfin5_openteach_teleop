import pytest

from elfin5_openteach_teleop.openteach_protocol import (
    OpenTeachPacketError,
    parse_pause_packet,
    parse_remote_packet,
)


def test_parse_remote_packet_pose_and_gripper():
    pose, gripper = parse_remote_packet(
        b"absolute|1.0,2.0,3.0|0.0,0.0,0.0,2.0|True|1,0,0|0,1,0|0,0,1"
    )

    assert pose == [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]
    assert gripper is True


def test_parse_remote_packet_rejects_malformed_pose():
    with pytest.raises(OpenTeachPacketError):
        parse_remote_packet(b"absolute|1.0,2.0|0.0,0.0,0.0,1.0|False")


def test_parse_pause_packet_matches_openteach_low_high():
    assert parse_pause_packet(b"Low") is False
    assert parse_pause_packet(b"High") is True
