#!/bin/bash
# Launch the NavOA navigation stack (move_base + velocity filter + status +
# goal timeout). Sources the ROS workspace (install_isolated) and the device
# profile.
#
# Usage:
#   ./nav.sh
#   ./nav.sh enable_map_server:=true map_file:=/path/to/map.yaml   # pass roslaunch args through

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "=== Sourcing workspace ==="
source /opt/ros/noetic/setup.bash
source "${SCRIPT_DIR}/install_isolated/setup.bash"
source src/NavOA_ros/device_profile.sh


echo "=== Launching NavOA navigation (NavOA_ros navoa_nav_only.launch) ==="
roslaunch NavOA_ros navoa_nav_only.launch "$@"

# sleep 2 
# roslaunch depth_obstacle_detector obstacle_detection.launch "$@"
