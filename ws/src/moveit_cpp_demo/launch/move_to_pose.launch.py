"""Run the C++ MoveGroupInterface demo (start the Panda demo.launch.py first)."""
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "moveit_resources_panda"
    ).to_moveit_configs()

    return LaunchDescription([
        Node(
            package="moveit_cpp_demo",
            executable="move_to_pose",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                {"use_sim_time": False},
            ],
        ),
    ])
