# System Architecture — SlamNav Runner

> **Language:** C++17. `runner_node.py` / `status_state.py` / `mode_manager.py` are
> superseded by the C++ nodes `runner_manager`, `status_state_node`, and `lidar_upsample`.

## Overview

```
┌─────────────────────────────────────────────────────────────────────────┐
│                       WEB LAYER (FastAPI)                               │
│  POST /api/mode/mapping  ──┐  roslibpy (WebSocket)                     │
│  POST /api/mode/stop-mapping │                                          │
│  GET  /api/status          ──┘                                          │
└──────────────────────────────┬──────────────────────────────────────────┘
                               │
                     rosbridge_server (port 9090)
                               │
                       /runner/command  (publish)
                       /runner/status   (subscribe)
                       /runner/mode     (subscribe)
                               │
┌──────────────────────────────┼──────────────────────────────────────────┐
│                    ROS LAYER (robot, processes)                        │
│  roslaunch runner full.launch mode:=manager                            │
│                                                                        │
│  ┌─ ALWAYS-ON (managed by roslaunch, NEVER killed) ──────────────────┐ │
│  │  sensors.launch:                                                   │ │
│  │    ├─ lidar_node          (/scan_raw → /scan)                     │ │
│  │    ├─ tof_ros             (/dev/robit-m8001 → /tof/*)             │ │
│  │    ├─ rf2o_laser_odometry (/odom_rf2o)                            │ │
│  │    ├─ camera              (/ascamera_hp60c, conditional)          │ │
│  │    └─ status_state_node   (enriched status)                       │ │
│  │  cartographer_node:                                                │ │
│  │    /start_trajectory, /finish_trajectory, /write_state,           │ │
│  │    /get_trajectory_states (services), /matching_score (topic)     │ │
│  │  cartographer_occupancy_grid_node                                  │ │
│  └────────────────────────────────────────────────────────────────────┘ │
│                                                                        │
│  ┌─ ROS NODES (restart if crash) ────────────────────────────────────┐ │
│  │  runner_manager (C++):                                             │ │
│  │    ├─ subscribes /runner/command                                   │ │
│  │    ├─ publishes /runner/status (JSON) + /runner/mode (string)     │ │
│  │    └─ Cartographer trajectory services + exploration child supervisor    │ │
│  └────────────────────────────────────────────────────────────────────┘ │
│                                                                        │
│  ┌─ ON-DEMAND CHILD (started/stopped by runner_manager) ─────────────┐ │
│  │  frontier exploration (mode:auto_mapping only)                        │ │
│  │  supervised by ExplorationProcessSupervisor (own session)         │ │
│  └────────────────────────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────────────────────┘
```

## The Three Layers

### Layer 1: Web App (FastAPI)

```python
from roslibpy import Ros, Topic

client = Ros("robot_ip", 9090)
cmd_pub = Topic(client, "/runner/command", "std_msgs/String")
cmd_pub.publish({"data": "mode:mapping"})
```

| Command | Action |
|---------|--------|
| `mode:mapping` | Start mapping trajectory |
| `mode:localization` / `stop_mapping` | Save map → finish → start localization |
| `mode:auto_mapping` | Mapping + frontier exploration |
| `mode:sensors` | Finish active trajectory (idle) |
| `save_map [name]` | Save current map to `.pbstream` |
| `list_maps` / `list maps` | List saved maps in JSON status |
| `status` | Publish fresh JSON status |
| `shutdown` | Finish trajectory + stop exploration child |

### Layer 2: ROS Nodes (the robot brain)

- **`runner_manager`** (C++) — subscribes `/runner/command`, translates commands into
  Cartographer service calls, publishes JSON status; supervises the exploration child.
- **`status_state_node`** (C++) — derives human-readable status:

| Source | Status topic | Values |
|--------|--------------|--------|
| `/matching_score` | `/localization_status` | LOCALIZED HIGH / LOW / LOST |
| trajectory states | `/Mapping_status` | MAPPING ON / LOCALIZATION ON / INITIALIZING / LOST |
| `/move_base/status` + `/NavOA_cmd_vel` | `/Nav_status` | IDLE / NAVIGATING / ARRIVED / FAILED / CANCELLED |
| `/map` + TF | `/monitor_map_boundary` | INSIDE_MAP / NEAR_BOUNDARY / OUT_OF_MAP |

### Layer 3: Always-On Processes (hardware)

Started with `roslaunch runner full.launch mode:=manager`, **never killed**: LiDAR, TOF,
camera, rf2o odometry, cartographer_node, status_state_node. Only **frontier exploration** is
started/stopped on demand.

## Mode Switching — How It Works

### Mode: MAPPING

```
runner_manager:
  1. Check Cartographer alive (probe /get_trajectory_states)
  2. If active trajectory: cache pose (TF map→base_link)
  3. /finish_trajectory
  4. /start_trajectory (config_mapping = livox_2d.lua, cached pose, reference)
  5. stop exploration child
  6. mode → MAPPING
```

### Mode: LOCALIZATION (stop_mapping)

```
runner_manager:
  1. Cache pose (abort → ERROR if no TF)
  2. /write_state  → map_<timestamp>.pbstream
  3. reference = first FINISHED trajectory
  4. /finish_trajectory
  5. /start_trajectory (config_localization = livox_2d_localization.lua, pose, reference)
  6. stop exploration child
  7. mode → LOCALIZATION
```

### Mode: SENSORS

```
  1. /finish_trajectory (any active)
  2. stop exploration child
  3. mode → SENSORS_ONLY
```

### Mode: AUTO_MAPPING

```
  1. Ensure mapping trajectory active
  2. launch exploration child (ExplorationProcessSupervisor)
  3. mode → AUTO_MAPPING
```

### Mode: SHUTDOWN

```
  1. /finish_trajectory (any active)
  2. stop exploration child
  3. pkill move_base/map_server/amcl → RECORDED ONLY (not executed)
  4. mode → SHUTTING_DOWN
```

## Why It's Seamless

Cartographer's **pose graph** keeps all trajectory data in memory. Finishing trajectory 0
leaves its submaps in the pose graph as `FINISHED`; starting trajectory 1 creates
constraints against them — the same mechanism as loading a `.pbstream`, but in-memory
with no disk I/O.

## The Invariant

| Component | Started by | Can be killed? |
|-----------|-----------|----------------|
| lidar_node / tof_ros / rf2o | roslaunch (top-level) | ❌ NEVER |
| camera | roslaunch (top-level) | ❌ NEVER (conditional) |
| status_state_node | roslaunch (top-level) | ✅ restarts if crashes |
| cartographer_node | roslaunch (top-level) | ❌ NEVER |
| runner_manager | roslaunch (top-level) | ✅ restarts if crashes |
| frontier exploration | child of runner_manager | ✅ killed on mode switch |

Mode switches change only which **Cartographer trajectory** is active.

## JSON Status Format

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

## Files

| File | Purpose |
|------|---------|
| `launch/full.launch` | top-level launcher with mode selection + manager mode |
| `launch/sensors.launch` | always-on: camera, lidar, TOF, rf2o, TF, status |
| `launch/mapping.launch` | sensors + Cartographer SLAM |
| `launch/localization.launch` | sensors + Cartographer localization + map_server |
| `launch/auto_mapping.launch` | sensors + Cartographer SLAM + exploration |
| `src/runner_manager_node.cpp` | lifecycle manager (C++) |
| `src/status_state_node.cpp` | enriched status publisher (C++) |
| `src/lidar_upsample.cpp` | angular upsampling node (C++) |
| `src/runner_logic.*` / `status_logic.*` / `exploration_supervisor.*` | ROS-free logic libraries |
| `script/run.sh` | shell convenience launcher (installed) |

## Dependencies

- lidar_ros, tof_ros (sensor drivers)
- NavOA_ros (navigation stack, serial bridge, controllers)
- explore_lite (autonomous exploration)
- cartographer_ros (SLAM and localization)
- rf2o_laser_odometry (laser odometry)
- rosbridge_server (FastAPI integration via roslibpy)
