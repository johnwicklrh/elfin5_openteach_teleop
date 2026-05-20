import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _load_yaml(package_name, relative_path):
    path = os.path.join(get_package_share_directory(package_name), relative_path)
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _load_text(package_name, relative_path):
    path = os.path.join(get_package_share_directory(package_name), relative_path)
    with open(path, "r", encoding="utf-8") as stream:
        return stream.read()


def generate_launch_description():
    params_file = PathJoinSubstitution([FindPackageShare("elfin5_openteach_teleop"), "config", "teleop.yaml"])
    servo_node_name = LaunchConfiguration("servo_node_name")
    start_servo = LaunchConfiguration("start_servo")
    start_openteach_receiver = LaunchConfiguration("start_openteach_receiver")
    start_input_adapter = LaunchConfiguration("start_input_adapter")
    start_oculus_reader = LaunchConfiguration("start_oculus_reader")

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    PathJoinSubstitution(
                        [
                            FindPackageShare("elfin5_pgea_support"),
                            "urdf",
                            "elfin5_with_pgea.urdf.xacro",
                        ]
                    ),
                ]
            ),
            value_type=str,
        )
    }
    robot_description_semantic = {
        "robot_description_semantic": _load_text("elfin5_pgea_support", "config/elfin5_with_pgea.srdf")
    }
    kinematics = _load_yaml("elfin5_ros2_moveit2", "config/kinematics.yaml")
    servo_params = {"moveit_servo": _load_yaml("elfin5_openteach_teleop", "config/elfin5_servo.yaml")}

    container = ComposableNodeContainer(
        name="elfin_servo_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        condition=IfCondition(start_servo),
    )
    servo = LoadComposableNodes(
        target_container="elfin_servo_container",
        condition=IfCondition(start_servo),
        composable_node_descriptions=[
            ComposableNode(
                package="moveit_servo",
                plugin="moveit_servo::ServoServer",
                name=servo_node_name,
                parameters=[robot_description, robot_description_semantic, kinematics, servo_params],
            )
        ],
    )

    input_adapter = Node(
        package="elfin5_openteach_teleop",
        executable="quest_input_adapter_node",
        name="quest_input_adapter",
        output="screen",
        parameters=[params_file],
        condition=IfCondition(start_input_adapter),
    )
    openteach_receiver = Node(
        package="elfin5_openteach_teleop",
        executable="openteach_zmq_receiver_node",
        name="openteach_zmq_receiver",
        output="screen",
        parameters=[params_file],
        condition=IfCondition(start_openteach_receiver),
    )
    oculus_reader = Node(
        package="elfin5_openteach_teleop",
        executable="oculus_reader_node",
        name="oculus_reader_node",
        output="screen",
        parameters=[params_file],
        condition=IfCondition(start_oculus_reader),
    )
    teleop_node = Node(
        package="elfin5_openteach_teleop",
        executable="teleop_node",
        name="elfin5_openteach_teleop",
        output="screen",
        parameters=[
            params_file,
            {
                "servo_twist_topic": ParameterValue(
                    [TextSubstitution(text="/"), servo_node_name, TextSubstitution(text="/delta_twist_cmds")],
                    value_type=str,
                ),
                "start_servo_service": ParameterValue(
                    [TextSubstitution(text="/"), servo_node_name, TextSubstitution(text="/start_servo")],
                    value_type=str,
                ),
                "unpause_servo_service": ParameterValue(
                    [TextSubstitution(text="/"), servo_node_name, TextSubstitution(text="/unpause_servo")],
                    value_type=str,
                ),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("servo_node_name", default_value="elfin_servo_node"),
            DeclareLaunchArgument("start_servo", default_value="true"),
            DeclareLaunchArgument("start_openteach_receiver", default_value="true"),
            DeclareLaunchArgument("start_input_adapter", default_value="false"),
            DeclareLaunchArgument("start_oculus_reader", default_value="false"),
            LogInfo(
                msg=(
                    "Starting Elfin5 OpenTeach teleop. "
                    "Default input is the jmcoholich/openteach Quest3 ZMQ receiver; "
                    "use start_oculus_reader only as a fallback."
                )
            ),
            container,
            servo,
            openteach_receiver,
            input_adapter,
            oculus_reader,
            teleop_node,
        ]
    )
