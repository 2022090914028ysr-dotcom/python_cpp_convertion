#!/bin/bash
# Save the current map into the nav_maps store in all formats.
#
# Usage: ./save_map.sh [map_name]
#
# Produces <map_name>.pbstream (Cartographer localization), plus
# <map_name>.pgm + <map_name>.yaml (map_server / navigation).
set -euo pipefail

MAP_NAME="${1:-map}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# Resolve the nav_maps/maps directory: installed share dir first, else source.
if command -v rospack >/dev/null 2>&1 && rospack find nav_maps >/dev/null 2>&1; then
  MAP_DIR="$(rospack find nav_maps)/maps"
else
  MAP_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)/maps"
fi
mkdir -p "${MAP_DIR}"
MAP_PATH="${MAP_DIR}/${MAP_NAME}"

# Source ROS so cartographer_ros_msgs and map_server are available.
if [ -z "${ROS_DISTRO:-}" ]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

echo "[1/3] Finishing trajectory (triggers final optimization)..."
rosservice call /finish_trajectory 0

echo "[2/3] Saving .pbstream -> ${MAP_PATH}.pbstream ..."
rosservice call /write_state \
  "{filename: '${MAP_PATH}.pbstream', include_unfinished_submaps: true}"

echo "[3/3] Saving .pgm + .yaml -> ${MAP_PATH} ..."
rosrun map_server map_saver -f "${MAP_PATH}"

echo ""
echo "Saved to:"
echo "  ${MAP_PATH}.pbstream  (Cartographer localization)"
echo "  ${MAP_PATH}.pgm       (map_server image)"
echo "  ${MAP_PATH}.yaml      (map_server metadata)"
