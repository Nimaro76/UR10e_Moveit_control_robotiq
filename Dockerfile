# Ubuntu 24.04 (Noble) + ROS 2 Jazzy + MoveIt 2
# Official ros image is Ubuntu 24.04 based and multi-arch (amd64 / arm64).
FROM ros:jazzy-ros-base-noble

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
# Set to false to skip the Universal Robots driver + UR MoveIt config
ARG INSTALL_UR=true

ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# ROS desktop (RViz), MoveIt 2 (C++ + Python API), ros2_control, Cyclone DDS, dev tools
#   C++ : moveit_ros_planning_interface (MoveGroupInterface, PlanningSceneInterface), moveit_visual_tools
#   Py  : moveit_py (MoveItPy, PlanningComponent), launch_param_builder
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-desktop \
        ros-jazzy-moveit \
        ros-jazzy-moveit-py \
        ros-jazzy-moveit-visual-tools \
        ros-jazzy-moveit-resources \
        ros-jazzy-launch-param-builder \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-ament-cmake-clang-format \
        python3-colcon-common-extensions \
        python3-colcon-mixin \
        python3-rosdep \
        python3-vcstool \
        python3-pip \
        python3-pytest \
        build-essential cmake ccache git gdb nano sudo bash-completion \
    && if [ "$INSTALL_UR" = "true" ]; then \
        apt-get install -y --no-install-recommends ros-jazzy-ur ros-jazzy-robotiq-description; \
    fi \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 ships a default "ubuntu" user with UID 1000; remove it so our user can take that UID
RUN if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && usermod -aG sudo,video,dialout ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

RUN rosdep init 2>/dev/null || true

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws
RUN mkdir -p src && rosdep update --rosdistro ${ROS_DISTRO}

# Source ROS and the workspace (if built) in every shell
RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash' >> ~/.bashrc \
    && echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' >> ~/.bashrc

# /ros_entrypoint.sh comes from the base image and sources ROS
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
