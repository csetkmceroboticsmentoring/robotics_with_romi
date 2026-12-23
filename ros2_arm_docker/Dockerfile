# ROS2 Humble image for Raspberry Pi (linux/arm64 / aarch64)
# Requires a 64-bit OS on the Pi (Ubuntu 22.04 or Raspberry Pi OS 64-bit).
# Official ros:humble-ros-base publishes linux/arm64; desktop/Gazebo images do not.
#
# Build on the Pi:
#   docker build -t ros2_arm:humble ros2_arm_docker
#
# Cross-build from x86_64 (needs buildx + QEMU):
#   docker buildx build --platform linux/arm64 -t ros2_arm:humble --load ros2_arm_docker
#
# Run on the Pi with host networking and robot hardware:
#   ./launch_docker_shell.sh
#   ROS_DOMAIN_ID=7 ./launch_docker_shell.sh

FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Build arguments for user setup
ARG USERNAME=ros2_user
ARG USER_UID=1000
ARG USER_GID=1000

# Robot, hardware, and build packages for the Pi
RUN apt-get update && apt-get install -y --no-install-recommends \
    # ROS2 robot packages (headless; no Gazebo / RViz)
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-xacro \
    ros-humble-urdf \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-controller-manager \
    ros-humble-joint-state-broadcaster \
    ros-humble-diff-drive-controller \
    ros-humble-teleop-twist-keyboard \
    ros-humble-joy \
    ros-humble-teleop-twist-joy \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-cv-bridge \
    ros-humble-gtsam \
    # Raspberry Pi hardware access
    i2c-tools \
    libi2c-dev \
    python3-smbus \
    gpiod \
    libgpiod-dev \
    python3-libgpiod \
    # Serial / USB devices (Arduino, lidar)
    setserial \
    # Qt6 / Eigen for inverse_kinematics_app_i2c and qt_cpp
    qt6-base-dev \
    libqt6opengl6-dev \
    libqt6serialport6-dev \
    libeigen3-dev \
    # OpenCV, Ceres Solver, and related development files
    libopencv-dev \
    python3-opencv \
    libceres-dev \
    # Build tools
    python3-pip \
    python3-colcon-common-extensions \
    python3-vcstool \
    python3-serial \
    build-essential \
    cmake \
    git \
    vim \
    curl \
    wget \
    # Network tools for ROS2 DDS
    net-tools \
    iputils-ping \
    sudo \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
    transforms3d \
    pyyaml \
    pyserial

# Create hardware groups used on Raspberry Pi, then a matching non-root user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && groupadd -f i2c \
    && groupadd -f gpio \
    && groupadd -f spi \
    && groupadd -f dialout \
    && groupadd -f input \
    && usermod -aG sudo,i2c,gpio,spi,dialout,input $USERNAME \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

RUN mkdir -p /ros2_ws && chown -R $USERNAME:$USERNAME /ros2_ws

RUN echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc && \
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /home/$USERNAME/.bashrc

COPY docker_entrypoint.sh /docker_entrypoint.sh
RUN chmod +x /docker_entrypoint.sh && chown $USERNAME:$USERNAME /docker_entrypoint.sh

WORKDIR /ros2_ws
USER $USERNAME

ENTRYPOINT ["/docker_entrypoint.sh"]
CMD ["bash"]
