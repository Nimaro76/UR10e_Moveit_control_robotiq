"""Run the MoveItPy demo (start the Panda demo.launch.py first for controllers)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .moveit_cpp(os.path.join(
            get_package_share_directory('moveit_py_demo'), 'config', 'moveit_py.yaml'))
        .to_moveit_configs()
    )

    return LaunchDescription([
        Node(
            package='moveit_py_demo',
            executable='move_to_pose',
            output='screen',
            parameters=[moveit_config.to_dict()],
        ),
    ])
