# runner — SlamNav System Launcher & Orchestrator

The central orchestrator package for the SlamNav robot workspace. It launches and
coordinates all other packages into coherent system modes and provides a topic-based
command interface for external applications (FastAPI, mobile app, etc.) via
`rosbridge_server`.

> **Language:** C++17. The orchestrator was migrated from Python — `runner_node.py`,
> `status_state.py`, and `mode_manager.py` are superseded by the C++ nodes
> `runner_manager`, `status_state_node`, and `lidar_upsample` and are **not installed**.

## Quick Start

```bash
# Source the workspace
source /opt/ros/noetic/setup.bash
source ~/Robit_SlamNav/NavOA_ws/install_isolated/setup.bash

# Mapping mode (build a new map)
roslaunch runner mapping.launch

# Localization + Navigation mode (use pre-built map)
roslaunch runner localization.launch

# Autonomous mapping mode (SLAM + navigation + frontier exploration)
roslaunch runner auto_mapping.launch

# Sensors only (debug / calibration)
roslaunch runner sensors.launch
```

Or use `full.launch` with a `mode` argument:

```bash
roslaunch runner full.launch mode:=manager
roslaunch runner full.launch mode:=mapping
roslaunch runner full.launch mode:=localization
roslaunch runner full.launch mode:=auto_mapping
roslaunch runner full.launch mode:=sensors
```

Or the shell convenience script:

```bash
./src/runner/script/run.sh mapping
```

## System Modes

| Mode | Sensors | Cartographer | NavOA | exploration | Use Case |
|------|---------|--------------|-------|------|----------|
| `sensors` | ✓ | — | — | — | Debug sensor stack |
| `mapping` | ✓ | SLAM | — | — | Build a new map |
| `localization` | ✓ | Localization | (external) | — | Navigate with existing map |
| `auto_mapping` | ✓ | SLAM | (external) | Exploration | Autonomous exploration |
| `manager` | ✓ | dynamic | dynamic | dynamic | Runtime mode switching via `/runner/command` |

## Build targets (`CMakeLists.txt`)

| Target | Type | Source | Installed |
|---|---|---|---|
| `runner_manager` | executable | `src/runner_manager_node.cpp` | ✓ |
| `status_state_node` | executable | `src/status_state_node.cpp` | ✓ |
| `lidar_upsample` | executable | `src/lidar_upsample.cpp` | ✓ |
| `runner_logic` | static lib | `src/runner_logic.cpp` | ✓ (linked) |
| `status_logic` | static lib | `src/status_logic.cpp` | ✓ (linked) |
| `exploration_supervisor` | static lib | `src/exploration_supervisor.cpp` | ✓ (linked) |
| `runner_logic_test` / `status_logic_test` / `exploration_supervisor_test` | tests | `src/*_test.cpp` | ✗ |

## Launch File Architecture

```
runner/
├── launch/
│   ├── sensors.launch       # Base: camera + lidar + TOF + rf2o + TF + status
│   ├── mapping.launch       # Sensors + Cartographer SLAM
│   ├── localization.launch  # Sensors + Cartographer localization + map_server
│   ├── auto_mapping.launch  # Sensors + Cartographer SLAM + frontier exploration
│   ├── full.launch          # Top-level: mode argument → any of the above
│   └── camera_imu_lidar.launch  # Minimal sensor test launcher
├── script/
│   ├── run.sh               # Shell convenience launcher (installed)
│   └── *.py                 # Legacy Python (superseded, not installed)
├── src/
│   ├── runner_manager_node.cpp / runner_logic.*
│   ├── status_state_node.cpp / status_logic.*
│   ├── exploration_supervisor.*
│   └── lidar_upsample.cpp
├── CMakeLists.txt
└── package.xml
```

## Programmatic Control (Manager Mode)

```bash
roslaunch runner full.launch mode:=manager
```

This starts `sensors.launch` + `cartographer_node` + `cartographer_occupancy_grid_node`
+ `runner_manager`.

### Command Protocol

Publish to `/runner/command` (`std_msgs/String`):

| Command | Action |
|---------|--------|
| `mode:mapping` or `start_mapping` | Finish active trajectory → start mapping trajectory |
| `mode:localization` or `stop_mapping` | write_state → finish → start localization trajectory |
| `mode:auto_mapping` | Ensure mapping + launch frontier exploration child |
| `mode:sensors` | Finish active trajectory (idle) |
| `status` | Publish fresh JSON status on `/runner/status` |
| `save_map [name]` | Save `.pbstream` (name optional; auto-timestamped) |
| `list_maps` / `list maps` | Re-publish status with `.pbstream` list |
| `shutdown` | Finish trajectory + stop exploration + SHUTTING_DOWN |

### JSON Status (published on `/runner/status`)

```json
{
  "mode": "MAPPING | LOCALIZATION | SENSORS_ONLY | AUTO_MAPPING | SWITCHING | ERROR",
  "timestamp": 1783758959.582,
  "trajectory": { "active_id": 0, "all_states": [1, 0] },
  "loc_status": "LOCALIZED HIGH | LOCALIZED LOW | LOST | UNKNOWN",
  "loc_score": 0.85,
  "map_status": "MAPPING ON | LOCALIZATION ON | INITIALIZING | LOST | UNKNOWN",
  "nav_status": "IDLE | NAVIGATING | ARRIVED | FAILED | CANCELLED | UNKNOWN",
  "oob_status": "INSIDE_MAP | NEAR_BOUNDARY | OUT_OF_MAP | UNKNOWN",
  "maps": ["map_123.pbstream", "Office_map.pbstream"],
  "cartographer_alive": true,
  "sensors_always_on": true,
  "error": ""
}
```

| Field | Source | Description |
|-------|--------|-------------|
| `mode` | `runner_manager` | Current system mode string |
| `trajectory.active_id` | `/get_trajectory_states` | Active trajectory ID or `null` |
| `trajectory.all_states` | `/get_trajectory_states` | 0=ACTIVE, 1=FINISHED, 2=FROZEN, 3=DELETED |
| `loc_status` / `loc_score` | `status_state_node` / `/matching_score` | localization health |
| `map_status` | `status_state_node` | trajectory + `/app/map_status` |
| `nav_status` | `status_state_node` | `/move_base/status` + cmd_vel activity |
| `oob_status` | `status_state_node` | `/map` + TF boundary detection |
| `maps` | filesystem | `.pbstream` files in `map_save_dir` |
| `cartographer_alive` | service probe | `/get_trajectory_states` responds |

## Runtime Mode Switching (How It Works)

`runner_manager` uses **Cartographer trajectory services** for seamless mode transitions
(in-memory pose-graph constraints), never killing/relaunching `cartographer_node`.

### stop_mapping (Map → Localize)

```
1. TF lookup map→base_link        → cache pose (abort if missing)
2. /write_state                   → save map_<timestamp>.pbstream
3. /get_trajectory_states         → find reference (FINISHED) trajectory
4. /finish_trajectory             → stop mapping trajectory
5. /start_trajectory              → start localization (config_localization)
```

### start_mapping (Localize → Map)

```
1. /finish_trajectory             → stop current trajectory
2. /start_trajectory              → start mapping (config_mapping)
3. stop exploration child (if running)
```

### Exploration child (exploration)

`runner_manager` supervises the exploration child via `ExplorationProcessSupervisor`: one child
session, signalled only after identity verification (pidfd + `/proc` start-time),
`SIGTERM` → wait → `SIGKILL`. Default argv: `roslaunch explore_lite explore_navoa.launch`
(override with `~explore_executable` / `~explore_args`).

### Shutdown semantics

`shutdown` finishes the active trajectory and stops the exploration child. The legacy `pkill`
of `move_base`/`map_server`/`amcl` is **recorded only, never executed**.

## Rosbridge / FastAPI Integration

```python
from roslibpy import Ros, Topic

client = Ros(robot_ip, port=9090)
client.run()
cmd_pub = Topic(client, '/runner/command', 'std_msgs/String')
cmd_pub.publish({'data': 'mode:mapping'})
```

Start rosbridge: `roslaunch rosbridge_server rosbridge_websocket.launch`

## Shell Aliases for Testing

```bash
alias r.map='rostopic pub /runner/command std_msgs/String "data: '\''mode:mapping'\''" -1'
alias r.loc='rostopic pub /runner/command std_msgs/String "data: '\''stop_mapping'\''" -1'
alias r.sensors='rostopic pub /runner/command std_msgs/String "data: '\''mode:sensors'\''" -1'
alias r.explore='rostopic pub /runner/command std_msgs/String "data: '\''mode:auto_mapping'\''" -1'
alias r.status='rostopic pub /runner/command std_msgs/String "data: '\''status'\''" -1; rostopic echo /runner/status -n1'
alias s.loc='rostopic echo /localization_status -n1'
alias s.map='rostopic echo /Mapping_status -n1'
alias s.nav='rostopic echo /Nav_status -n1'
alias s.oob='rostopic echo /monitor_map_boundary -n1'
```

## Dependencies

- lidar_ros (LiDAR driver)
- tof_ros (M8001 TOF driver)
- NavOA_ros (navigation stack, serial bridge, controllers)
- explore_lite (autonomous exploration)
- cartographer_ros (SLAM and localization)
- rf2o_laser_odometry (laser odometry)
- rosbridge_server (FastAPI integration via roslibpy)
