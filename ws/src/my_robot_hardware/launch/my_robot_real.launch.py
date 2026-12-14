"""Bring up the REAL robot: UR10e through ur_robot_driver, Robotiq 2F-85 through
my_robot_hardware, MoveIt move_group and RViz.

    ros2 launch my_robot_hardware my_robot_real.launch.py robot_ip:=<UR IP>

Without a robot (same controllers, mock hardware):

    ros2 launch my_robot_hardware my_robot_real.launch.py robot_ip:=0.0.0.0 use_mock_hardware:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotSubstitution, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_nodes(context):
    description_xacro = os.path.join(
        get_package_share_directory("my_robot_description"), "urdf", "my_robot.urdf.xacro")

    # move_group must see the same kinematics as the driver (calibration included).
    mappings = {
        "use_real_hardware": "true",
        "use_mock_hardware": "true",  # ros2_control tags are irrelevant to MoveIt
        "ur_type": LaunchConfiguration("ur_type").perform(context),
        "kinematics_params": LaunchConfiguration("kinematics_params").perform(context),
    }

    moveit_config = (
        MoveItConfigsBuilder("my_robot", package_name="my_robot_hardware")
        .robot_description(file_path=description_xacro, mappings=mappings)
        .robot_description_semantic(file_path="config/moveit/my_robot_real.srdf.xacro")
        .robot_description_kinematics(file_path="config/moveit/kinematics.yaml")
        .joint_limits(file_path="config/moveit/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
        arguments=["-d", os.path.join(
            get_package_share_directory("my_robot_moveit_config"), "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    )
    return [move_group, rviz]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("robot_ip", description="IP address of the UR controller."),
        DeclareLaunchArgument("ur_type", default_value="ur10e"),
        DeclareLaunchArgument(
            "use_mock_hardware", default_value="false",
            description="true: run everything without a robot (mock arm and gripper)."),
        DeclareLaunchArgument(
            "kinematics_params",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", "ur10e",
                 "default_kinematics.yaml"]),
            description="Calibration of YOUR robot (from ur_calibration). Strongly recommended."),
        DeclareLaunchArgument("headless_mode", default_value="false"),
        DeclareLaunchArgument("reverse_ip", default_value="0.0.0.0"),
        DeclareLaunchArgument("tool_voltage", default_value="24"),
        DeclareLaunchArgument("tool_device_name", default_value="/tmp/ttyUR"),
        DeclareLaunchArgument("tool_tcp_port", default_value="54321"),
        DeclareLaunchArgument("gripper_speed", default_value="255", description="0..255"),
        DeclareLaunchArgument("gripper_force", default_value="128", description="0..255"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        # The gripper is on the tool port, so tool communication is on whenever the robot is real.
        DeclareLaunchArgument(
            "use_tool_communication",
            default_value=NotSubstitution(LaunchConfiguration("use_mock_hardware"))),
    ]

    # ros2_control node, UR controllers, dashboard client, tool-communication tty, etc.
    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"])),
        launch_arguments={
            "ur_type": LaunchConfiguration("ur_type"),
            "robot_ip": LaunchConfiguration("robot_ip"),
            "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
            "headless_mode": LaunchConfiguration("headless_mode"),
            "use_tool_communication": LaunchConfiguration("use_tool_communication"),
            "tool_device_name": LaunchConfiguration("tool_device_name"),
            "tool_tcp_port": LaunchConfiguration("tool_tcp_port"),
            "description_launchfile": PathJoinSubstitution(
                [FindPackageShare("my_robot_hardware"), "launch", "rsp.launch.py"]),
            "initial_joint_controller": "scaled_joint_trajectory_controller",
            "launch_rviz": "false",
        }.items(),
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
            "--param-file", PathJoinSubstitution(
                [FindPackageShare("my_robot_hardware"), "config", "gripper_controller.yaml"]),
        ],
        output="screen",
    )

    return LaunchDescription(
        args + [ur_control, gripper_controller_spawner, OpaqueFunction(function=moveit_nodes)])
