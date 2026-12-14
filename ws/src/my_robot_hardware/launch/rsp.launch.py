"""robot_state_publisher for the real robot (UR10e + Robotiq 2F-85).

ur_robot_driver's ur_control.launch.py includes this file (description_launchfile). It only
passes robot_ip and ur_type; the other values come from my_robot_real.launch.py, whose
launch configurations are visible here. The defaults below apply when run standalone.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# (argument name, default)
XACRO_ARGS = [
    ("robot_ip", "0.0.0.0"),
    ("ur_type", "ur10e"),
    ("use_mock_hardware", "false"),
    ("headless_mode", "false"),
    ("reverse_ip", "0.0.0.0"),
    ("kinematics_params", PathJoinSubstitution(
        [FindPackageShare("ur_description"), "config", "ur10e", "default_kinematics.yaml"])),
    ("use_tool_communication", "true"),
    ("tool_voltage", "24"),
    ("tool_device_name", "/tmp/ttyUR"),
    ("tool_tcp_port", "54321"),
    ("gripper_speed", "255"),
    ("gripper_force", "128"),
]


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default) for name, default in XACRO_ARGS]

    command = [
        PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
        PathJoinSubstitution(
            [FindPackageShare("my_robot_description"), "urdf", "my_robot.urdf.xacro"]),
        " use_real_hardware:=true",
    ]
    for name, _ in XACRO_ARGS:
        command += [f" {name}:=", LaunchConfiguration(name)]

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": ParameterValue(Command(command), value_type=str)}],
    )

    return LaunchDescription(declared + [robot_state_publisher])
