#!/usr/bin/env bash

set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
sensor_pid=""
bridge_pid=""
no_keyboard=0

if [[ "${1:-}" == "--no-keyboard" ]]; then
	no_keyboard=1
elif [[ -n "${1:-}" ]]; then
	echo "Usage: $0 [--no-keyboard]" >&2
	exit 1
fi

stop_launch() {
	local pid="$1"
	local label="$2"
	if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
		echo "Stopping $label..."
		kill -INT "$pid" 2>/dev/null || true
		wait "$pid" 2>/dev/null || true
	fi
}

cleanup() {
	stop_launch "$bridge_pid" "motor command bridge"
	stop_launch "$sensor_pid" "sensor launch"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cd "$WORKSPACE"
source /opt/ros/noetic/setup.bash
source "$WORKSPACE/install_isolated/setup.bash"

echo "Starting sensors..."
roslaunch runner sensors.launch &
sensor_pid=$!

master_ready=false
for attempt in {1..60}; do
	if ! kill -0 "$sensor_pid" 2>/dev/null; then
		wait "$sensor_pid" || true
		echo "Sensor launch exited before ROS master became ready." >&2
		exit 1
	fi

	if rosnode list 2>/dev/null | grep -q '^/rosout$'; then
		master_ready=true
		break
	fi

	sleep 0.5
done

if [[ "$master_ready" != true ]]; then
	echo "Timed out waiting for the sensor launch to start ROS master." >&2
	exit 1
fi

echo "Starting motor command bridge..."
roslaunch NavOA_ros bot_runner.launch &
bridge_pid=$!

bridge_ready=false
for attempt in {1..60}; do
	if ! kill -0 "$bridge_pid" 2>/dev/null; then
		wait "$bridge_pid" || true
		echo "Motor command bridge exited before becoming ready." >&2
		exit 1
	fi

	if rostopic info /cmd_vel 2>/dev/null | grep -q 'velocity_subscriber'; then
		bridge_ready=true
		break
	fi

	sleep 0.5
done

if [[ "$bridge_ready" != true ]]; then
	echo "Timed out waiting for the motor bridge to subscribe to /cmd_vel." >&2
	exit 1
fi

if [[ "$no_keyboard" == "1" ]]; then
	echo "Bridge is ready. Keyboard skipped. Ctrl-C stops sensors and the motor bridge."
	wait "$sensor_pid" "$bridge_pid"
else
	echo "Bridge is ready. Starting keyboard teleoperation."
	echo "Use i/, to move, j/l to turn, and k or Space to stop; Ctrl-C exits."
	rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
		_speed:=0.25 _turn:=0.5 cmd_vel:=/cmd_vel
fi
