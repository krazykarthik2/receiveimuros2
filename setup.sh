#!/bin/bash
set -e

# 1. Force environment to Jazzy
export ROS_DISTRO=jazzy
export ROS_PYTHON_VERSION=3
source /opt/ros/jazzy/setup.bash

echo "Configuring workspace..."

# 2. Re-organize src if needed
mkdir -p src
if [ -d "imu_viz" ]; then mv imu_viz src/; fi

# 3. Clone micro-ros-agent and msgs (Jazzy branches) to guarantee they are available
if [ ! -d "src/micro-ros-agent" ]; then
    git clone -b jazzy https://github.com/micro-ROS/micro-ROS-Agent.git src/micro-ros-agent
fi
if [ ! -d "src/micro_ros_msgs" ]; then
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_msgs.git src/micro_ros_msgs
fi

# 4. Explicitly install exact dependencies via apt
# This bypasses the flaky `rosdep` tool which is timing out and failing to resolve keys.
echo "Installing explicit dependencies via apt..."
sudo apt-get update
sudo apt-get install -y \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-rviz2 \
    ros-jazzy-micro-ros-msgs \
    python3-colcon-common-extensions

# 5. Build only our specific packages
echo "Building workspace..."
colcon build --symlink-install --packages-select micro_ros_msgs micro_ros_agent imu_viz --parallel-workers $(nproc)

echo "Setup complete. Only Jazzy packages are built and ready."
