"""Run the commander with the kinematics (IK) config MoveGroupInterface needs for pose targets.

    ros2 launch my_robot_commander_cpp commander.launch.py                          # simulation
    ros2 launch my_robot_commander_cpp commander.launch.py use_real_hardware:=true  # UR10e
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def commander_node(context):
    if LaunchConfiguration("use_real_hardware").perform(context) == "true":
        path = os.path.join(get_package_share_directory("my_robot_hardware"),
                            "config", "moveit", "kinematics.yaml")
    else:
        path = os.path.join(get_package_share_directory("my_robot_moveit_config"),
                            "config", "kinematics.yaml")
    with open(path) as f:
        kinematics = yaml.safe_load(f)

    return [Node(
        package="my_robot_commander_cpp",
        executable="commander",
        output="screen",
        parameters=[{"robot_description_kinematics": kinematics}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_real_hardware", default_value="false"),
        OpaqueFunction(function=commander_node),
    ])
