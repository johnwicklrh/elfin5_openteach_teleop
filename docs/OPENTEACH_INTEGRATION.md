# OpenTeach Integration Notes

This project uses `jmcoholich/openteach` as the Quest3 controller frontend instead of maintaining a custom Quest input stack.

The OpenTeach controller fork changed the original hand-tracking OpenTeach flow into a controller-based flow. The Quest APK sends right-controller pose, controller frame offsets, gripper trigger state, and pause/resume state to the workstation over ZMQ. The Franka example consumes those packets directly inside its Franka operator. For Elfin5 we keep the same input protocol, but replace the Franka-specific operator with a ROS 2 adapter.

The resulting boundary is:

```text
OpenTeach Quest3 APK
  -> ZMQ remote pose on port 8125
  -> ZMQ pause/resume on port 8100
elfin5_openteach_teleop/openteach_zmq_receiver_node
  -> /quest/right_hand_pose
  -> /quest/joy
elfin5_openteach_teleop/teleop_node
  -> /elfin_servo_node/delta_twist_cmds
  -> /pgea_gripper/set_closed
MoveIt Servo
  -> /elfin_arm_controller/joint_trajectory
```

The ROS node intentionally does not depend on OpenTeach Python internals. It only implements the small wire protocol that the Quest APK already speaks. That keeps the Elfin5 package buildable inside a normal ROS 2 Foxy workspace and avoids pulling Deoxys/Franka dependencies into the Elfin5 stack.

Button semantics are normalized into the internal `QuestInputAdapter` mapping. OpenTeach `B` pause/resume becomes the teleop deadman plus a short reset-anchor pulse when resuming. OpenTeach right trigger becomes the PGEA gripper open/closed signal. This matches the OpenTeach controller workflow: press `B` to reposition or resume the controller anchor, then move the controller relative to that anchor to control the robot.

The fallback `oculus_reader_node` remains available for USB debugging, but it is no longer the main path.
