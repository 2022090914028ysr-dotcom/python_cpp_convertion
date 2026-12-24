# NavOA — Mapping, Localization & Neural-Network Navigation

A ROS 1 (Noetic) navigation stack for a differential-drive robot on the Rockchip
**RK3572** (RKNN3 NPU). It combines **Cartographer** SLAM/localization with the
**NavOA** neural local planner (DUNE/PAN) and a multi-layer **velocity safety filter**.

The stack is **C++17** (no Conda, no PyTorch at runtime — DUNE inference runs on the
NPU via RKNN). This README is the entry point; detailed reference docs live in
[`Docs/`](Docs/).

---

## 1. Packages

| Package | Role |
|---|---|
| `NavOA_ros` | Neural local planner (`navoa_node`), safety filter (`vel_filter`), waypoint splitter (`path_segment_publisher`), serial bridge, IMU, motor driver |
| `runner` | System orchestrator (`runner_manager`, `status_state_node`), top-level launch files |
| `carto_ws` | Google Cartographer + `cartographer_ros` (forked, with kidnap recovery) |
| `lidar_ros` | NVistar VP100/T10 2D LiDAR driver |
| `tof_ros` | M8001 6-channel TOF driver (character device) |
| `rf2o_laser_odometry` | Range-flow laser odometry |
| `explore_lite` (`m-explore-noetic-devel/explore`) | Frontier-based autonomous exploration |
| `ascam_ws` | HP60C depth camera driver + visual processing |
| `depth_obstacle_detector` | Depth-image obstacle detection |
| `marl_mapping` | *(legacy, superseded by `explore_lite`)* |

---

## 2. Hardware & device nodes

Target board: **RK3572** (`rknpu3`). An **RK3588** (`rknpu2`) target is also supported —
switch it in [`src/NavOA_ros/device_profile.sh`](src/NavOA_ros/device_profile.sh)
(`DEVICE=rk3572` is the default).

| Device | Node | Notes |
|---|---|---|
| NPU | `/dev/rknpu3` | RKNN3 inference; run user in `rknpu` group |
| LiDAR | `/dev/ttyS2` | 230400 baud |
| IMU | `/dev/ttyS4` | 230400 baud |
| Motor (bridge) | `/dev/ttyS1` | 460800 baud |
| Motor (velocity) | `/dev/ttyS7` | CSV |
| TOF (M8001) | `/dev/robit-m8001` | custom character device |
| Ultrasonic (legacy) | `/dev/ttyS3`, `/dev/ttyS7` | 115200 baud |
| Depth camera | USB (HP60C) | udev rule required |

Full system-level requirements (permissions, udev rules, drivers) are in
[`Docs/SYSTEM_REQUIREMENTS.md`](Docs/SYSTEM_REQUIREMENTS.md).

---

## 3. Build

Prerequisites (Ubuntu 20.04, aarch64, ROS Noetic) and the full package list are in
[`prerequisite.txt`](prerequisite.txt). Third-party libs (OSQP, RKNN,
`cartographer_ros_msgs`) are vendored under `tools/thirdparty/`.

```bash
cd /userdata/humanoid_slamNav/NavOA_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# Select board (RK3572 default) — exports RKNN_BACKEND / RKNN_TARGET / model
source src/NavOA_ros/device_profile.sh

# Dev build (NavOA_ros only)
./build_navoa.sh

# Full release build (.deb → installs to /data/app/nav)
./build_release_cpp.sh

or 
#manual build (all packages, no .deb):
cd /userdata/humanoid_slamNav/NavOA_ws

source /opt/ros/noetic/setup.bash
source src/NavOA_ros/device_profile.sh

export CMAKE_PREFIX_PATH="${PWD}/tools/thirdparty/dep_overlay:${CMAKE_PREFIX_PATH:-/opt/ros/noetic}"
catkin_make_isolated --install -j4 -DCATKIN_WHITELIST_PACKAGES="runner" -DRKNN_BACKEND="${RKNN_BACKEND}" -DCMAKE_BUILD_TYPE=Release

source install_isolated/setup.bash
```

---

## 4. Run

### 4.1 Sensor stack (always-on)

```bash
./sensor.sh                          # lidar + TOF + rf2o + TF + status
# or
roslaunch runner sensors.launch
```

### 4.2 Mapping (build a new map)

```bash
roslaunch runner mapping.launch      # sensors + Cartographer SLAM
```

Drive the robot around, then save:

```bash

rosservice call /finish_trajectory 0
rosservice call /write_state "{filename: '/userdata/humanoid_slamNav/NavOA_ws/src/carto_ws/src/cartographer_ros/cartographer_ros/map/humanoid1.pbstream', include_unfinished_submaps: true}"

rosrun map_server map_saver -f /userdata/humanoid_slamNav/NavOA_ws/src/carto_ws/src/cartographer_ros/cartographer_ros/map/humanoid1

```

### 4.3 Localization (navigate on a saved map)

```bash
roslaunch runner localization.launch # Cartographer localization + map_server
./nav.sh                             # move_base + NavOA controller
# then send a 2D Nav Goal in RViz
```

### 4.4 Manager mode (runtime mode switching)

```bash
roslaunch runner full.launch mode:=manager
```

Publish commands to `/runner/command` (`std_msgs/String`):

```bash
rostopic pub /runner/command std_msgs/String "mode:mapping"
rostopic pub /runner/command std_msgs/String "stop_mapping"       # save map → localize
rostopic pub /runner/command std_msgs/String "mode:auto_mapping"
rostopic pub /runner/command std_msgs/String "mode:sensors"
rostopic pub /runner/command std_msgs/String "save_map MyMap"
rostopic pub /runner/command std_msgs/String "status"             # → /runner/status (JSON)
```

### 4.5 Autonomous exploration

After Cartographer + `move_base`/NavOA are running:

```bash
roslaunch explore_lite explore_navoa.launch
```

### 4.6 Web / remote control

`rosbridge_server` on port **9090** exposes `/runner/command` and `/runner/status` to
FastAPI/web clients (see [`Docs/RUNNER_ORCHESTRATOR.md`](Docs/RUNNER_ORCHESTRATOR.md)).

---

## 5. Documentation index

| Document | Topic |
|---|---|
| [`Docs/SYSTEM_OVERVIEW.md`](Docs/SYSTEM_OVERVIEW.md) | Architecture, capabilities, modes |
| [`Docs/SYSTEM_ARCHITECTURE.md`](Docs/SYSTEM_ARCHITECTURE.md) | Layered architecture, invariant table |
| [`Docs/DATA_FLOW.md`](Docs/DATA_FLOW.md) | TF tree, topics, serial protocols |
| [`Docs/NAVOA_NAVIGATION_STACK.md`](Docs/NAVOA_NAVIGATION_STACK.md) | NavOA_ros package (C++) |
| [`Docs/RUNNER_ORCHESTRATOR.md`](Docs/RUNNER_ORCHESTRATOR.md) | runner package (C++) |
| [`Docs/SENSOR_SUBSYSTEM.md`](Docs/SENSOR_SUBSYSTEM.md) | LiDAR / TOF / IMU / camera |
| [`Docs/CARTOGRAPHER_INTEGRATION.md`](Docs/CARTOGRAPHER_INTEGRATION.md) | Cartographer SLAM + localization |
| [`Docs/AUTONOMOUS_EXPLORATION.md`](Docs/AUTONOMOUS_EXPLORATION.md) | explore_lite frontier exploration |
| [`Docs/RKNN3_PORTING_GUIDELINE.md`](Docs/RKNN3_PORTING_GUIDELINE.md) | rknpu2→rknpu3 build/layout conventions |
| [`Docs/SYSTEM_REQUIREMENTS.md`](Docs/SYSTEM_REQUIREMENTS.md) | System/board requirements (for system engineers) |
| [`Docs/LIMITATIONS_AND_KNOWN_ISSUES.md`](Docs/LIMITATIONS_AND_KNOWN_ISSUES.md) | Limitations & known issues |
| [`prerequisite.txt`](prerequisite.txt) | Build prerequisites (system + toolchain) |
