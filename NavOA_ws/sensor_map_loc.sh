#!/bin/bash
# Launch the sensor stack (depth camera + LiDAR + rf2o odometry + TF) from the
# runner package. Sources the ROS workspace
# environment, matching start_nav_stack.sh.
#
# Usage:
#   ./sensor.sh
#   ./sensor.sh use_camera:=false use_ultrasonic:=true   # pass roslaunch args through

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "=== Sourcing workspace ==="
source /opt/ros/noetic/setup.bash
source "${SCRIPT_DIR}/install_isolated/setup.bash"
source src/NavOA_ros/device_profile.sh

echo "=== Launching sensors (runner sensors.launch) ==="
roslaunch runner sensors.launch
sleep 3

echo "=== Launching Cartographer localization ==="
roslaunch cartographer_ros livox_2d_localization.launch "$@"
# roslaunch cartographer_ros livox_2d.launch "$@"