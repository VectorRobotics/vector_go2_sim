#!/bin/bash
# Launch Go2 Gazebo simulation with Nav2
# Usage: ./launch_go2_gazebo.sh [mode] [additional_args]
#   mode: nav (default) or slam
# Example: ./launch_go2_gazebo.sh slam
# Example: ./launch_go2_gazebo.sh nav rviz:=false

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "${SCRIPT_DIR}")"

# Use system Python first (required for ROS2 on Ubuntu with conda installed)
export PATH=/usr/bin:$PATH

source /opt/ros/humble/setup.bash

if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source "${WS_DIR}/install/setup.bash"
else
    echo "ERROR: Workspace not built. Run: cd ${WS_DIR} && colcon build --symlink-install"
    exit 1
fi

ros2 launch vector_go2_gazebo full_stack.launch.py mode:=${1:-nav} "${@:2}"
