# Architecture

```mermaid
flowchart LR
    Q["OpenTeach Quest3 APK"] --> Z["OpenTeachZmqReceiver"]
    Z --> P["/quest/right_hand_pose"]
    Z --> J["/quest/joy"]
    P --> A["QuestInputAdapter"]
    J --> A
    A --> C["ControllerState"]
    C --> D["DroidRelativeController"]
    D --> R["Elfin5RobotAdapter"]
    D --> G["PGEAGripperAdapter"]
    R --> S["MoveIt Servo"]
    S --> E["Elfin5"]
    C --> W["LeRobotDatasetWriter"]
    R --> W
```

The package's key rule is that `DroidRelativeController` is pure Python and does not know about ROS. The input backend, robot adapter, gripper adapter, and dataset writer are intentionally separate.

The main input backend is now `jmcoholich/openteach`: Quest3 controller APK packets are received over ZMQ and normalized into `/quest/right_hand_pose` plus `/quest/joy`. The old USB OculusReader path remains only as a fallback/debug backend.

## Future MuJoCo Adapter

The MuJoCo path should implement the same robot state/action contract:

```text
RobotState(tcp_pose, joints, gripper_opening)
TeleopAction(linear_velocity, angular_velocity, target_tcp_pose, gripper_closed)
```

That keeps sim and real aligned for LeRobot/OpenPI data collection.
