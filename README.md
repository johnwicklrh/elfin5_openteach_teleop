# Elfin5 OpenTeach Teleop

Quest3 controller teleoperation and LeRobot-oriented data collection for Elfin5 + PGEA.

This package now treats `jmcoholich/openteach` as the primary Quest input frontend. The OpenTeach Quest3 APK streams controller pose, pause/resume state, and gripper trigger state over ZMQ. This ROS 2 package only does the Elfin5-specific part: receive OpenTeach input, convert it to MoveIt Servo commands, drive the PGEA gripper, and record a lightweight LeRobot-style event stream.

## Project Boundary

```text
Quest3 controller frontend: jmcoholich/openteach APK and ZMQ protocol
OpenTeach-to-ROS bridge: openteach_zmq_receiver_node in this package
Elfin5 robot adapter: MoveIt Servo /delta_twist_cmds in this package
PGEA gripper adapter: /pgea_gripper/set_closed in this package
Dataset exporter: LeRobot-oriented JSON/JSONL now, parquet/video later
MuJoCo sim: future adapter, likely OpenTeach/XRoboToolkit-style relative-pose interface
```

The old USB `oculus_reader_node` is kept only as a fallback/debug input path. The recommended path is OpenTeach APK -> `openteach_zmq_receiver_node` -> `/quest/right_hand_pose` + `/quest/joy` -> `teleop_node`.

## Docker Runtime

This project is expected to run inside a ROS 2 Foxy Docker container with GUI and USB/network access. On the Ubuntu host:

```bash
mkdir -p ~/elfin_ws/src
xhost +local:root
docker pull osrf/ros:foxy-desktop
```

Create a GUI + USB enabled container:

```bash
docker run -it \
  --name elfin5_quest_foxy_gui \
  --net=host \
  --ipc=host \
  --privileged \
  -e DISPLAY=$DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v ~/elfin_ws:/root/elfin_ws \
  -v /dev/bus/usb:/dev/bus/usb \
  -v /run/udev:/run/udev:ro \
  --device=/dev/dri \
  osrf/ros:foxy-desktop \
  bash
```

If the container already exists:

```bash
docker start elfin5_quest_foxy_gui
docker exec -it elfin5_quest_foxy_gui bash
```

If you need a clean container:

```bash
docker rm -f elfin5_quest_foxy_gui
```

Inside the container, install dependencies:

```bash
apt update
apt install -y \
  android-tools-adb \
  git \
  python3-colcon-common-extensions \
  python3-pip \
  python3-rosdep \
  python3-yaml \
  python3-zmq \
  ros-foxy-controller-manager \
  ros-foxy-gazebo-ros-pkgs \
  ros-foxy-gazebo-ros2-control \
  ros-foxy-joint-state-controller \
  ros-foxy-joint-trajectory-controller \
  ros-foxy-moveit \
  ros-foxy-moveit-servo \
  ros-foxy-robot-state-publisher \
  ros-foxy-ros2-control \
  ros-foxy-ros2-controllers \
  ros-foxy-rviz2 \
  ros-foxy-tf2-ros \
  ros-foxy-xacro \
  usbutils

python3 -m pip install numpy pyzmq pure-python-adb
rosdep init || true
rosdep update || true
```

Upload only the active packages to `/root/elfin_ws/src/`:

```text
dh_pgea50_26_description/
elfin5_pgea_support/
elfin5_openteach_teleop/
```

Do not upload `_archive/`, old `elfin5_quest_teleop/`, old Quest2ROS2 experiments, or temporary folders.

## Build

```bash
cd /root/elfin_ws
source /opt/ros/foxy/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro foxy

colcon build --symlink-install --packages-select \
  dh_pgea50_26_description \
  elfin5_pgea_support \
  elfin5_openteach_teleop \
  --event-handlers console_direct+

source install/setup.bash
```

## Quest3 OpenTeach Setup

Install the Quest3 controller APK from the OpenTeach controller fork:

```text
jmcoholich/openteach: VR/APK/FrankaRemoteTrackingV2.apk
```

In the headset, launch the OpenTeach app. If you do not see the controller laser pointer, press `B`. Open the menu, choose `Change IP Address`, enter the Ubuntu host IP address, then click `Stream`. The Quest and Docker host must be on the same network. Because the container uses `--net=host`, the IP you enter is the host machine IP, not an internal Docker IP.

OpenTeach controller semantics:

```text
B button          pause/resume teleoperation and reset the controller anchor
right trigger    toggle gripper open/closed
right controller relative pose controls the robot end-effector
```

This package receives the OpenTeach packets on:

```text
8125  remote controller pose + gripper state
8100  pause/resume state
```

The receiver republishes normalized ROS topics:

```text
/quest/right_hand_pose  geometry_msgs/PoseStamped
/quest/joy              sensor_msgs/Joy
```

## Run Order

Terminal 1: start Elfin5/Gazebo/MoveIt.

```bash
cd /root/elfin_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

ros2 launch elfin5_pgea_support elfin5_vision_demo.launch.py \
  gazebo_gui:=true \
  use_rviz:=true \
  start_detector:=false \
  show_debug_window:=false
```

Terminal 2: start OpenTeach-style Elfin5 teleop.

```bash
cd /root/elfin_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

ros2 launch elfin5_openteach_teleop teleop.launch.py
```

Terminal 3: verify the chain.

```bash
ros2 topic hz /quest/right_hand_pose
ros2 topic echo /quest/joy
ros2 topic echo /elfin_servo_node/delta_twist_cmds
ros2 topic echo /elfin_arm_controller/joint_trajectory
ros2 control list_controllers
```

Expected flow:

```text
OpenTeach APK streams to ports 8125/8100
/quest/right_hand_pose updates at headset/controller rate
/quest/joy changes when B/trigger state changes
B resume makes teleop active and resets the controller anchor
moving the right controller publishes /elfin_servo_node/delta_twist_cmds
MoveIt Servo publishes /elfin_arm_controller/joint_trajectory
Gazebo/RViz robot moves
```

If `/quest/right_hand_pose` is empty, the Quest app is not streaming to the host IP or port 8125 is blocked/in use. If `/elfin_servo_node/delta_twist_cmds` has output but `/elfin_arm_controller/joint_trajectory` is empty, the issue is in MoveIt Servo startup/configuration rather than Quest input.

## Fallback USB Reader

The package still contains the previous USB/ADB OculusReader node for debugging. It is not the recommended path now.

```bash
adb devices
ros2 launch elfin5_openteach_teleop teleop.launch.py \
  start_openteach_receiver:=false \
  start_oculus_reader:=true
```

Use this only if the OpenTeach APK path is unavailable.

## Data Output

The first version writes a LeRobot-oriented lightweight dataset:

```text
openteach_lerobot_dataset/
  session.json
  events.jsonl
```

The event fields intentionally follow LeRobot concepts:

```text
observation.state.joints
observation.state.tcp_pose
observation.state.gripper_opening
controller.position
controller.orientation
action.linear_velocity
action.angular_velocity
action.target_tcp_pose
task
timestamp
```

This is not the final LeRobot parquet/video format yet. It is the stable control/data contract that the final exporter will convert.
