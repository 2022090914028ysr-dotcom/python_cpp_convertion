#!/usr/bin/env bash
# Dev build: build NavOA_ros only. Backend/model/target come from
# src/NavOA_ros/device_profile.sh (edit DEVICE= there to switch boards).
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Source ROS if not already sourced.
if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/noetic/setup.bash ]; then
  source /opt/ros/noetic/setup.bash
fi

# Single switch: RKNN backend + model + target.
source "${ROOT_DIR}/src/NavOA_ros/device_profile.sh"

# Vendored cartographer_ros_msgs overlay (self-contained).
export CMAKE_PREFIX_PATH="${ROOT_DIR}/tools/thirdparty/dep_overlay:${CMAKE_PREFIX_PATH:-/opt/ros/noetic}"

echo "Building NavOA_ros: RKNN_BACKEND=${RKNN_BACKEND}  model=${NAV_RKNN_MODEL}  target=${RKNN_TARGET}"

cd "${ROOT_DIR}"
catkin_make_isolated --install -j4 -DCATKIN_WHITELIST_PACKAGES="NavOA_ros" \
            -DRKNN_BACKEND="${RKNN_BACKEND}" \
            -DCMAKE_BUILD_TYPE=Release "$@"
