# Runner Orchestrator — System Lifecycle Management

> **Package:** `runner` — `src/runner/`
> **Language:** C++17 (the Python `runner_node.py` / `status_state.py` / `mode_manager.py`
> have been superseded by C++ nodes and are no longer installed)

---

## 1. Purpose

The `runner` package is the central orchestrator for the SlamNav system. It:

1. Provides the top-level launch file (`full.launch`) that brings up all subsystems.
2. Implements runtime mode switching via Cartographer trajectory services (`runner_manager`).
3. Publishes enriched system status derived from multiple ROS topics (`status_state_node`).
4. Manages the exploration subprocess (the only dynamically managed process).
5. Exposes a topic-based command interface for external applications (FastAPI/web).

---

## 2. C++ migration note

The runner package was migrated from Python to C++17. The CMake build installs three C++
executables; the legacy Python scripts in `script/` are **not** installed:

| Python (legacy, not installed) | C++ (current) | ROS-free logic library |
|---|---|---|
| `script/runner_node.py`, `script/mode_manager.py` | `runner_manager` (`src/runner_manager_node.cpp`) | `runner_logic` |
| `script/status_state.py` | `status_state_node` (`src/status_state_node.cpp`) | `status_logic` |
| `script/lidar_upsample.py` | `lidar_upsample` (`src/lidar_upsample.cpp`) | — |
| — | exploration child supervision | `exploration_supervisor` |

`script/run.sh` (the shell convenience launcher) is still installed.

---

## 3. Launch architecture

### 3.1 full.launch — top-level entry point

```bash
roslaunch runner full.launch mode:=manager
```

| Argument | Default | Values |
|----------|---------|--------|
| `mode` | `manager` | manager, mapping, localization, auto_mapping, sensors |
| `use_camera` | `false` | true, false |
| `use_ultrasonic` | `true` | true, false |
| `launch_rviz` | `false` | true, false |

| Mode | What it launches |
|------|------------------|
| `manager` | `sensors.launch` + `cartographer_node` (livox_2d.lua) + `cartographer_occupancy_grid_node` + `runner_manager` |
| `mapping` | `mapping.launch` = sensors + Cartographer SLAM (livox_2d.lua) |
| `localization` | `localization.launch` = sensors + `map_server` + Cartographer localization + occupancy grid |
| `auto_mapping` | `auto_mapping.launch` = sensors + Cartographer SLAM + frontier exploration |
| `sensors` | `sensors.launch` only (no Cartographer) |

**`mode:=manager` is the primary production mode.** In manager mode `sensors.launch` and
`cartographer_node` run at the roslaunch **top level** and are never killed; `runner_manager`
switches modes only through Cartographer trajectory services and the exploration child process.

### 3.2 sensors.launch — always-on sensor stack

Active components (current `sensors.launch`):

1. `ascamera` HP60C depth camera *(conditional on `use_camera`)*
2. `lidar_ros` LiDAR — `/dev/ttyS2` @ 230400 → `/scan_raw`
3. `lidar_upsample` — `/scan_raw` → `/scan` (factor 8)
4. `tof_ros` TOF M8001 — `/dev/robit-m8001` → `/tof/*`
5. static TF publishers (`base_footprint → base_link`, `base_footprint → imu_link`)
6. `rf2o_laser_odometry` → `/odom_rf2o`
7. `align_leg_origin` (leg odometry re-anchor to rf2o)
8. `status_state_node` (enriched status)

The legacy `serial_cmd_vel_imu_bridge`, `imu_mux`, `multi_ultrasonic_scan`,
`navoa_nav_only` and `rosbridge_server` sections are **commented out** in the current
launch file (ultrasonic was replaced by TOF; NavOA/rosbridge are started separately).

### 3.3 Launch file dependencies

```
full.launch (mode:=manager)
  ├── sensors.launch              ← always-on sensor stack
  ├── cartographer_node           ← SLAM engine (trajectory services only)
  ├── cartographer_occupancy_grid_node
  └── runner_manager              ← lifecycle manager (C++)

full.launch (mode:=mapping)        → mapping.launch
full.launch (mode:=localization)   → localization.launch
full.launch (mode:=auto_mapping)   → auto_mapping.launch
full.launch (mode:=sensors)        → sensors.launch
```

---

## 4. runner_manager — system lifecycle manager (C++)

Node `runner_manager` (a thin ROS adapter around the ROS-free `runner::RunnerCore`).
Graph name: `runner_manager`.

### 4.1 Topics

| Direction | Topic | Type | Notes |
|---|---|---|---|
| pub | `/runner/status` | `std_msgs/String` (latched) | JSON status |
| pub | `/runner/mode` | `std_msgs/String` (latched) | simple mode string |
| sub | `/runner/command` | `std_msgs/String` | command input |
| sub | `/localization_status` | `std_msgs/String` | from `status_state_node` |
| sub | `/Mapping_status` | `std_msgs/String` | from `status_state_node` |
| sub | `/Nav_status` | `std_msgs/String` | from `status_state_node` |
| sub | `/monitor_map_boundary` | `std_msgs/String` | from `status_state_node` |
| sub | `/matching_score` | `std_msgs/Float32` | Cartographer score |

### 4.2 Command set

| Command | Action |
|---------|--------|
| `mode:mapping` / `start_mapping` | Finish active trajectory → start mapping (`config_mapping`) |
| `mode:localization` / `stop_mapping` | write_state → finish → start localization (`config_localization`) |
| `mode:sensors` | Finish active trajectory, idle |
| `mode:auto_mapping` | Ensure mapping trajectory → launch exploration child |
| `save_map [name]` / `save map [name]` | write_state to `map_<timestamp>.pbstream` (or named) |
| `list_maps` / `list maps` | Re-publish status (with map list) |
| `status` | Re-publish status |
| `shutdown` | Finish trajectory + stop exploration + set SHUTTING_DOWN |

### 4.3 Mode strings

`STARTUP`, `SENSORS_ONLY`, `MAPPING`, `LOCALIZATION`, `AUTO_MAPPING`, `SWITCHING`,
`SHUTTING_DOWN`, `ERROR`.

### 4.4 Private parameters

| Parameter | Default | Purpose |
|---|---|---|
| `config_dir` | `<cartographer_ros>/configuration_files` | Lua config directory |
| `map_save_dir` | `<cartographer_ros>/../../../map` | `.pbstream` save directory |
| `config_mapping` | `livox_2d.lua` | mapping Lua config |
| `config_localization` | `livox_2d_localization.lua` | localization Lua config |
| `map_frame` / `base_frame` | `map` / `base_link` | TF frames for pose caching |
| `tf_timeout` | `1.0` | pose lookup timeout (s) |
| `explore_executable` / `explore_args` | `roslaunch explore_lite explore_navoa.launch` | exploration child argv override |
| `explore_stop_timeout` | `3.0` | exploration stop timeout (s) |

### 4.5 Mode-switch sequences (from `runner_logic.cpp`)

**→ Mapping:** check Cartographer alive → if an active trajectory exists, cache pose,
`/finish_trajectory` → `/start_trajectory(config_mapping, pose, reference)` → stop exploration → `MAPPING`.

**→ Localization:** cache pose (abort to `ERROR` if no TF) → `/write_state(map_<ts>.pbstream)`
→ find reference → `/finish_trajectory` → `/start_trajectory(config_localization, pose, reference)`
→ stop exploration → `LOCALIZATION`.

**→ Sensors:** finish any active trajectory → stop exploration → `SENSORS_ONLY`.

**→ Auto mapping:** ensure mapping trajectory → launch exploration child → `AUTO_MAPPING`.

### 4.6 Subprocess & shutdown semantics (behavior change vs Python)

- frontier exploration is spawned by **`ExplorationProcessSupervisor`** (`exploration_supervisor.hpp`):
  one child in its own **session**, signalled only after the child identity is verified
  (pidfd + `/proc` start-time), `SIGTERM` → wait → `SIGKILL`. It never signals other process groups.
- **`pkill` is recorded but never executed.** `shutdown` cleanup *notes* the patterns
  `{"move_base", "map_server", "amcl"}` (logged as `pkill recorded not executed`) — NavOA
  process killing is intentionally left out of this node.
- On `shutdown`, `runner_manager` only finishes the active trajectory and stops the exploration child.

---

## 5. status_state_node — enriched status publisher (C++)

Node `status_state_node` (ROS adapter around `status_state::StatusCore`). Graph name: `status_state`.

### 5.1 Published topics (all latched `std_msgs/String`)

| Topic | Source | Values |
|---|---|---|
| `/localization_status` | `/matching_score` + timeout | LOCALIZED HIGH (≥0.7) / LOW (≥0.3) / LOST (<0.3 / timeout) |
| `/Mapping_status` | `/get_trajectory_states` + `/app/map_status` | MAPPING ON / LOCALIZATION ON / INITIALIZING / LOST |
| `/Nav_status` | `/move_base/status` + `/NavOA_cmd_vel` | IDLE / NAVIGATING / ARRIVED / FAILED / CANCELLED |
| `/monitor_map_boundary` | `/map` OccupancyGrid + TF | INSIDE_MAP / NEAR_BOUNDARY / OUT_OF_MAP |

### 5.2 Subscriptions

`/matching_score` (Float32), `/app/map_status` (String), `/move_base/status`
(GoalStatusArray), `/NavOA_cmd_vel` (Twist), `/map` (OccupancyGrid).

### 5.3 Private parameters

| Parameter | Default | Purpose |
|---|---|---|
| `rate` | 1.0 Hz | publish loop rate |
| `score_ok` / `score_warn` | 0.7 / 0.3 | localization thresholds |
| `score_timeout` | 5.0 s | matching-score loss timeout |
| `nav_idle_timeout` | 2.0 s | navigation idle timeout |
| `warn_distance_m` / `exit_hysteresis_m` | 0.5 / 0.1 | map boundary warn + hysteresis |
| `treat_unknown_as_oob` | true | unknown cells out-of-bounds |
| `use_tight_bbox` | true | known-cell bounding box |
| `map_settle_time_s` | 3.0 | settle window after map switch |
| `oob_wall_threshold` | 90 | occupancy threshold for OOB |
| `robot_frame` / `map_frame` / `map_topic` | base_link / map / `/map` | boundary check frames/topic |

---

## 6. External interface (unchanged)

### 6.1 For FastAPI / Web App developers

```python
from roslibpy import Ros, Topic
client = Ros("robot_ip", 9090)
cmd_pub = Topic(client, "/runner/command", "std_msgs/String")
cmd_pub.publish({"data": "mode:mapping"})
```

### 6.2 For ROS developers

```bash
rostopic pub /runner/command std_msgs/String "mode:mapping"
rostopic pub /runner/command std_msgs/String "stop_mapping"
rostopic echo /runner/status
rostopic echo /localization_status
```

---

## 7. JSON status format

Published on `/runner/status` (`std_msgs/String`):

```json
{
  "mode": "MAPPING",
  "timestamp": 1783758959.582,
  "trajectory": { "active_id": 2, "all_states": [1, 3, 0] },
  "loc_status": "LOCALIZED HIGH",
  "loc_score": 0.85,
  "map_status": "MAPPING ON",
  "nav_status": "IDLE",
  "oob_status": "INSIDE_MAP",
  "maps": ["map_123.pbstream", "Office.pbstream"],
  "cartographer_alive": true,
  "sensors_always_on": true,
  "error": ""
}
```

Trajectory states: `0=ACTIVE`, `1=FINISHED`, `2=FROZEN`, `3=DELETED`.

---

## 8. File reference

| File | Purpose |
|------|---------|
| `launch/full.launch` | top-level launcher with `mode` argument |
| `launch/sensors.launch` | always-on sensor stack (camera/lidar/TOF/rf2o/status) |
| `launch/mapping.launch` | sensors + Cartographer SLAM |
| `launch/localization.launch` | sensors + Cartographer localization + map_server |
| `launch/auto_mapping.launch` | sensors + Cartographer SLAM + exploration |
| `launch/camera_imu_lidar.launch` | minimal sensor test launcher |
| `src/runner_manager_node.cpp` | lifecycle manager (C++) |
| `src/status_state_node.cpp` | enriched status publisher (C++) |
| `src/lidar_upsample.cpp` | angular upsampling node (C++) |
| `src/runner_logic.cpp/.hpp` | ROS-free mode/command decisions |
| `src/status_logic.cpp/.hpp` | ROS-free status derivation |
| `src/exploration_supervisor.cpp/.hpp` | exploration child process supervisor |
| `script/run.sh` | shell convenience launcher (installed) |
| `script/*.py` | legacy Python (superseded, not installed) |
