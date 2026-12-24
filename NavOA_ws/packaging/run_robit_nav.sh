#!/bin/bash
set -euo pipefail

# Robit Navigation runtime entry point (C++ build, no conda).
# rosbridge_server is the only remaining Python node and runs on the SYSTEM
# python (python3-twisted / python3-autobahn via apt), not conda.

NAV_BASE="/data/app/nav"

export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:${PATH}"
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}

# ROS setup.bash references unbound variables; disable nounset while sourcing.
set +u
source /opt/ros/noetic/setup.bash
source "${NAV_BASE}/setup.bash"
set -u

# Ensure ROS shared libraries are on the linker path (libtf.so, libceres.so, etc.)
export LD_LIBRARY_PATH="/opt/ros/noetic/lib:${LD_LIBRARY_PATH:-}"

echo "Starting Robit Navigation Stack (C++)..."
# rosbridge (system python), sensors, cartographer localization, NavOA navigation.
roslaunch --wait rosbridge_server rosbridge_websocket.launch port:=9090 &
roslaunch --wait runner sensors.launch use_camera:=false use_ultrasonic:=true &
roslaunch --wait cartographer_ros livox_2d_localization.launch &
roslaunch --wait NavOA_ros navoa_nav_only.launch &
# status_state_node is launched by runner/sensors.launch (no separate status_state.py).
wait || true
