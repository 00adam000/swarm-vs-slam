# ROS 2 Jazzy + Gazebo Harmonic on Ubuntu 24.04 (noble)
FROM osrf/ros:jazzy-desktop

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ubuntu

# Gazebo Harmonic is the official pairing for Jazzy and comes in through ros_gz.
# SLAM Toolbox + Nav2 cover the swarm-vs-slam group project.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-slam-toolbox \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-teleop-twist-keyboard \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-pytest \
        python3-matplotlib \
        python3-pandas \
        git nano less sudo bash-completion \
        mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# The noble image already has user "ubuntu" (UID 1000), which matches the host user,
# so files created in the container stay owned by you on the host.
RUN echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && usermod -aG video,render ${USERNAME} 2>/dev/null || true

USER ${USERNAME}
RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> ~/.bashrc \
    && echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' >> ~/.bashrc

WORKDIR /home/${USERNAME}/ros2_ws
