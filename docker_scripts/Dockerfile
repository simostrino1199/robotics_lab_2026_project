FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install ROS 2 Jazzy + Gazebo Harmonic + ros2_control + Nav2 + Vision dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-aruco-ros \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-cv-bridge \
    ros-jazzy-image-transport \
    ros-jazzy-rqt-image-view \
    ros-jazzy-xacro \
    ros-jazzy-teleop-twist-keyboard \
    python3-opencv \
    python3-numpy \
    python3-matplotlib \
    python3-colcon-common-extensions \
    libeigen3-dev \
    mesa-utils \
    libgl1-mesa-dri \
    git \
    nano \
    curl \
    sudo \
    && rm -rf /var/lib/apt/lists/*

# Configure non-root user (UID/GID 1000 matching host user)
RUN if id -u ubuntu >/dev/null 2>&1; then \
        mkdir -p /home/ubuntu && \
        usermod -l user -d /home/user -m ubuntu; \
    else \
        useradd -m -s /bin/bash -u 1000 user; \
    fi && \
    (getent group ubuntu >/dev/null 2>&1 && groupmod -n user ubuntu || true) && \
    (getent group video >/dev/null 2>&1 || groupadd -r video) && \
    (getent group render >/dev/null 2>&1 || groupadd -r render) && \
    echo "user:user" | chpasswd && \
    usermod -aG sudo,video,render user && \
    chown -R user:user /home/user && \
    echo "user ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

USER user
WORKDIR /home/user/ros2_ws

# Auto-source ROS 2 Jazzy and workspace in bash
RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/user/.bashrc && \
    echo "if [ -f /home/user/ros2_ws/install/setup.bash ]; then source /home/user/ros2_ws/install/setup.bash; fi" >> /home/user/.bashrc

CMD ["/bin/bash"]
