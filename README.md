# UR10e + Robotiq 2F-85 control with MoveIt 2

Control a Universal Robots **UR10e** and its **Robotiq 2F-85** two-finger gripper with **MoveIt 2** on ROS 2 Jazzy.
Everything runs in a Docker container (Ubuntu 24.04).

- The arm is driven by the official `ur_robot_driver`.
- The gripper is driven by a custom `ros2_control` hardware interface (`my_robot_hardware`).
  It talks Modbus RTU to the gripper through the UR tool-flange RS-485 port (UR tool communication), so no extra USB cable is needed.
- MoveIt plans for both the `arm` and `gripper` groups. A C++ commander node exposes simple topics to move the robot and open/close the gripper.
- A mock-hardware mode runs the same pipeline without a robot.

## Repository layout

```
Dockerfile, docker-compose*.yml   ROS 2 Jazzy + MoveIt 2 + UR driver + robotiq_description image
ws/src/
  my_robot_description/    URDF/xacro: UR10e + Robotiq 2F-85 (real), and a simple 6-DOF arm + gripper (simulation)
  my_robot_hardware/       Robotiq gripper ros2_control plugin (Modbus RTU), real-robot launch, MoveIt config for the UR10e
  my_robot_moveit_config/  MoveIt Setup Assistant config for the simulated arm
  my_robot_bringup/        Bringup of the simulated arm (mock hardware + move_group + RViz)
  my_robot_commander_cpp/  C++ MoveGroupInterface commander node (topics for joint targets and gripper)
  moveit_cpp_demo/         Minimal MoveGroupInterface example (Panda)
  moveit_py_demo/          Minimal MoveItPy example (Panda)
```

## Build and start the container

```bash
export HOST_UID=$(id -u) HOST_GID=$(id -g)   # so files in ws/src keep your ownership
xhost +local:docker                          # allow GUI windows (RViz) from the container
docker compose up -d --build
docker compose exec ros bash
```

With an NVIDIA GPU (needs the NVIDIA Container Toolkit):

```bash
docker compose -f docker-compose.yml -f docker-compose.nvidia.yml up -d --build
```

The container uses host networking, so it can reach the robot directly. `ws/src` on the host is mounted at `~/ws/src`.

Rebuild the image (`--build`) after any change to the `Dockerfile`.
The real-robot launch needs `ros-jazzy-robotiq-description`, which older images do not have.

## Build the workspace

Inside the container:

```bash
cd ~/ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run without a robot (mock hardware)

Same controllers and MoveIt config as the real robot, with mock arm and gripper:

```bash
ros2 launch my_robot_hardware my_robot_real.launch.py robot_ip:=0.0.0.0 use_mock_hardware:=true
```

RViz opens with the UR10e and gripper. Drag the marker, then "Plan & Execute".

## Run the real UR10e + Robotiq gripper

### Robot setup (once)

1. On the teach pendant, install the **External Control** URCap and add it to a program. Set the host IP to the PC running this container.
2. Mount the Robotiq 2F-85 on the tool flange.
   The launch file enables tool communication at 24 V, 115200 baud, no parity, 1 stop bit, which is what the gripper needs.
   Disable the Robotiq URCap's own gripper control if installed, because only one client can own the RS-485 port.
3. Recommended: extract your robot's calibration so MoveIt and the driver use the exact kinematics:

   ```bash
   ros2 launch ur_calibration calibration_correction.launch.py \
     robot_ip:=<UR IP> target_filename:=$HOME/ws/src/my_robot_calibration.yaml
   ```

### Launch

```bash
ros2 launch my_robot_hardware my_robot_real.launch.py robot_ip:=<UR IP> \
  kinematics_params:=$HOME/ws/src/my_robot_calibration.yaml
```

Then press play on the External Control program on the pendant.

This starts:

- `ur_robot_driver` (ros2_control node, `scaled_joint_trajectory_controller`, dashboard client, tool-communication tty at `/tmp/ttyUR`)
- the Robotiq hardware interface and `gripper_controller`
- MoveIt `move_group` and RViz

Useful launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `robot_ip` | (required) | IP of the UR controller |
| `use_mock_hardware` | `false` | Run without a robot |
| `kinematics_params` | UR default | Calibration file of your robot |
| `reverse_ip` | `0.0.0.0` | PC IP the robot connects back to |
| `headless_mode` | `false` | Send the control script directly, without the External Control URCap (robot must be in Remote Control mode) |
| `gripper_speed` | `255` | Gripper speed, 0..255 |
| `gripper_force` | `128` | Gripper force, 0..255 |
| `launch_rviz` | `true` | Start RViz |

MoveIt groups and named states (from `my_robot_hardware/config/moveit/my_robot_real.srdf.xacro`):

- `arm`: `home` (arm straight up; check the workspace before using it on the real robot)
- `gripper`: `gripper_open`, `gripper_close`, `gripper_half_close`

> Safety: keep the emergency stop within reach. Test new motions in mock mode first, and start with a low speed slider on the pendant.

## Commander node

`my_robot_commander_cpp` wraps `MoveGroupInterface` for the `arm` and `gripper` groups. Start it in a second terminal, after the robot bringup:

```bash
ros2 launch my_robot_commander_cpp commander.launch.py use_real_hardware:=true   # UR10e
ros2 launch my_robot_commander_cpp commander.launch.py                           # simulated arm
```

Send commands:

```bash
# Open / close the gripper
ros2 topic pub --once /open_gripper example_interfaces/msg/Bool "{data: true}"
ros2 topic pub --once /open_gripper example_interfaces/msg/Bool "{data: false}"

# Move the arm to 6 joint values (rad)
ros2 topic pub --once /joint_command example_interfaces/msg/Float64MultiArray \
  "{data: [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]}"
```

The class also provides `goToNamedTarget()` and `goToPoseTarget()` (with optional Cartesian path) for use in your own code.

## Simulated custom arm

A simple 6-DOF arm with a gripper, used for learning and testing the commander:

```bash
ros2 launch my_robot_bringup my_robot.launch.xml
```

## MoveIt API examples (Panda)

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
# second terminal:
ros2 launch moveit_cpp_demo move_to_pose.launch.py   # C++ MoveGroupInterface
ros2 launch moveit_py_demo  move_to_pose.launch.py   # Python MoveItPy
```

## Stop

```bash
docker compose down
```
