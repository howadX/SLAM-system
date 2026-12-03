FROM ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential clang clangd clang-format clang-tidy cmake ninja-build ccache \
    gdb gdbserver git pkg-config libeigen3-dev libgtest-dev \
    python3-colcon-common-extensions python3-rosdep \
    libfreenect-dev freenect \
    ros-jazzy-rviz2 ros-jazzy-camera-calibration ros-jazzy-rtabmap-launch \
    ros-jazzy-rtabmap-rviz-plugins qtwayland5 \
    ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-mcap ros-jazzy-tf2-tools \
    valgrind && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-depth-image-proc ros-jazzy-camera-info-manager libopencv-dev mesa-utils \
    libepoxy-dev libgl1-mesa-dev libglew-dev libx11-dev libwayland-dev libxkbcommon-dev wayland-protocols \
    libboost-serialization-dev libboost-filesystem-dev libboost-system-dev \
    ros-jazzy-cv-bridge ros-jazzy-message-filters ros-jazzy-tf2-ros \
    ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-std-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN usermod -l dev -d /home/dev -m ubuntu && groupmod -n dev ubuntu \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /home/dev/.bashrc
USER dev
RUN mkdir -p /tmp/zed-runtime && chmod 700 /tmp/zed-runtime
WORKDIR /workspaces/SLAM-system
