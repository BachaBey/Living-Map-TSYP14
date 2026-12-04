# ROS 2 Jazzy image for the Living Map robot (Raspberry Pi 4, arm64).
# Everything the robot needs at runtime is baked in, so it runs with no internet or WiFi.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-slam-toolbox \
      ros-jazzy-navigation2 \
      ros-jazzy-robot-localization \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-tf2-ros \
      python3-serial \
      python3-paho-mqtt \
      git cmake build-essential \
    && rm -rf /var/lib/apt/lists/*

# YDLIDAR SDK (C++ library used by the ROS 2 driver)
RUN git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git /tmp/YDLidar-SDK \
    && cmake -S /tmp/YDLidar-SDK -B /tmp/YDLidar-SDK/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/YDLidar-SDK/build -j4 \
    && cmake --install /tmp/YDLidar-SDK/build \
    && rm -rf /tmp/YDLidar-SDK

# YDLIDAR ROS 2 driver, built into its own underlay workspace
RUN mkdir -p /opt/ydlidar_ws/src \
    && git clone --depth 1 -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git /opt/ydlidar_ws/src/ydlidar_ros2_driver \
    && . /opt/ros/jazzy/setup.sh \
    && cd /opt/ydlidar_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# Our own packages live in /ws/src (mounted from ~/living_map/ROS2 on the Pi) and are built on start
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/ydlidar_ws/install/setup.bash' >> /root/.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc
WORKDIR /ws
