# NavOA Navigation Stack

> **Package:** `NavOA_ros` — `src/NavOA_ros/`
> **Language:** C++17 (the package was migrated from Python; the `scripts/*.py` files no longer exist)
> **License:** GPL-3.0-or-later

---

## 1. Overview

NavOA (**N**eural-network **av**oidance **O**ptimization **A**voidance) is a
deep-learning-driven local planner that runs **alongside** `move_base` rather than
inside it:

- `move_base` owns **global planning** (`global_planner/GlobalPlanner`) and costmap management.
- `navoa_node` owns **local planning** (DUNE/PAN neural networks + NRMP risk-aware QP) and **control**.
- `vel_filter` is the **safety layer** between the planner and the motor driver.

```
move_base (global planner only)
   │  /move_base/GlobalPlanner/plan  (nav_msgs/Path)
   ├── path_segment_publisher ──► /split_goal  (next waypoint)
   │                                   │  (also: replan + recovery monitor)
   └── navoa_node  ◄── /initial_path  (remapped to the plan) ──┘
           │  /NavOA_cmd_vel  (remapped to /cmd_vel_tem)
           ▼
        vel_filter  (safety filter)
           │  /cmd_vel
           ▼
   motor driver (velocity_subscriber / serial_cmd_vel_imu_bridge)
```

Everything below describes the **current C++ code**, not the legacy Python nodes.

---

## 2. Package structure

```
NavOA_ros/
├── CMakeLists.txt                # builds all C++ nodes + static libs, RKNN backend switch
├── device_profile.sh             # single switch DEVICE=rk3572|rk3588 → backend + model + target
├── package.xml
├── cfg/
│   └── RefSpeed.cfg              # dynamic_reconfigure for ref_speed (0.0..5.0)
├── launch/
│   ├── navoa_nav_only.launch     # move_base + NavOA (external localization)
│   ├── local_avoidance_only.launch# lidar + vel_filter, no map/goal
│   ├── bot_runner.launch         # velocity_subscriber (direct cmd_vel → motor)
│   └── teleop_bridge.launch      # teleop_bridge
├── param/
│   ├── base_local_planner_params.yaml
│   ├── costmap_common_params.yaml / global_costmap_params.yaml / local_costmap_params.yaml
│   ├── amcl_params.yaml / localization_recovery_params.yaml
│   └── slam_toolbox*.yaml
├── src/                          # ← the real code (C++)
│   ├── navoa_ros/                #   ROS-facing layer
│   │   ├── navoa_node.cpp        #     main node (thin ROS adapter around Controller)
│   │   ├── navoa_core.cpp/.hpp   #     control decisions (goal/waypoint/external/heading)
│   │   └── navoa_config.cpp/.hpp #     YAML config + override order
│   ├── navoa/                    #   planner (path sampling, tracking, arrival, nominal)
│   │   └── navoa_planner.cpp/.hpp
│   ├── pan/                      #   PAN (Proximal Alternating Minimization)
│   │   └── pan_solver.cpp/.hpp
│   ├── dune/                     #   DUNE model + RKNN runtime (rknpu2 / rknpu3 backends)
│   │   ├── dune_model.hpp
│   │   ├── dune_model.cpp        #     RKNPU2 (RK3588) backend
│   │   └── dune_model_rknn3.cpp  #     RKNPU3 (RK3572) backend
│   ├── nrmp/                     #   NRMP risk-aware QP (OSQP, statically linked)
│   │   └── nrmp_solver.cpp/.hpp
│   ├── imu/                      #   WIT IMU protocol + serial device
│   ├── motor/                    #   motor protocol + serial port
│   └── *.cpp                     #   standalone ROS nodes (see §4)
├── example/gazebo_limo/
│   ├── launch/NavOA_gazebo_limo.launch   # the NavOA controller bringup (included by navoa_nav_only)
│   ├── config/NavOA_planner_limo.yaml    # planner config (DUNE/PAN/NRMP parameters)
│   ├── config/costmap_*.yaml, *_planner_params.yaml
│   ├── pretrain_limo/            # model + weight files (see §6)
│   ├── maps/  rviz/  world/
│   └── dune_train_limo.py/.yaml  # training (Python, not part of runtime)
├── NavOA/                        # legacy Python training/reference code (not installed)
├── real_robot_cmd/               # legacy Python IMU/motor scripts (not installed)
└── README_rknn.md, NAVIGATION_RECOVERY_IMPROVEMENTS.md
```

---

## 3. Build targets (from `CMakeLists.txt`)

### 3.1 Static libraries (the algorithm core, C++17)

| Library | Source | Role |
|---|---|---|
| `dune_model` | `src/dune/dune_model.cpp` **or** `dune_model_rknn3.cpp` | DUNE network forward via RKNN |
| `nrmp_solver` | `src/nrmp/nrmp_solver.cpp` | NRMP quadratic program (links OSQP static) |
| `pan_solver` | `src/pan/pan_solver.cpp` | PAN loop: DUNE → NRMP, `iter_num` rounds |
| `navoa_planner` | `src/navoa/navoa_planner.cpp` | Initial path, tracking index, arrival, nominal integration |
| `navoa_config` | `src/navoa_ros/navoa_config.cpp` | YAML config loading + override order |
| `navoa_core` | `src/navoa_ros/navoa_core.cpp` | Control decisions (goal/waypoint/external/heading/button) |

Dependency chain: `navoa_node` → `navoa_core` + `navoa_planner` → `pan_solver` →
`dune_model` + `nrmp_solver`. OSQP is linked **statically**; the RKNN runtime is linked
**dynamically** (`librknn3_api.so` for rknpu3, `/usr/lib/librknnrt.so` for rknpu2).

### 3.2 Executables (installed)

| Executable | Source | Purpose |
|---|---|---|
| `navoa_node` | `src/navoa_ros/navoa_node.cpp` | Main planner/controller node |
| `vel_filter` | `src/vel_filter.cpp` | Safety velocity filter (TOF/laser/camscan bumper) |
| `path_segment_publisher` | `src/path_segment_publisher.cpp` | Global-plan → waypoints + replan/recovery |
| `multi_ultrasonic_scan` | `src/multi_ultrasonic_scan.cpp` | Ultrasonic sensor driver (being replaced by TOF) |
| `velocity_subscriber` | `src/velocity_subscriber.cpp` | `/cmd_vel` → motor serial |
| `serial_cmd_vel_imu_bridge` | `src/serial_cmd_vel_imu_bridge.cpp` | Bidirectional cmd_vel/IMU serial bridge |
| `imu_publisher` | `src/imu_publisher.cpp` | WIT IMU → `sensor_msgs/Imu` |
| `imu_mux` | `src/imu_mux.cpp` | IMU multiplexer (primary + fallback) |
| `teleop_bridge` | `src/teleop_bridge.cpp` | Keyboard teleop |
| `localization_recovery` | `src/localization_recovery.cpp` | Localization failure detection |
| `align_leg_origin` | `src/align_leg_origin_node.cpp` | Align leg odometry origin to rf2o |
| `map_control` / `map_odom_freezer` | `src/map_control_node.cpp` / `map_odom_freezer_node.cpp` | Legacy helpers |
| `vel_filter_debug_monitor` / `data_logger` / `voice_goal_router` | `src/*.cpp` | Utility nodes |
| `goal_publisher_node` / `send_forward_goal` | `src/*.cpp` | Goal utilities |

Test-only executables (not installed): `motor_protocol_test`, `motor_pty_test`,
`imu_protocol_test`, `imu_pty_test`, `imu_mux_logic_test`, `navoa_core_test`,
and the `*_baseline` frozen-case binaries under `src/{dune,nrmp,pan,navoa}`.

---

## 4. Node reference

### 4.1 `navoa_node` — the local planner / controller

Thin ROS adapter around `navoa::core::Controller` (see `navoa_node.cpp`). It runs a loop
at `control_rate` Hz (default **50**), looks up `map_frame_ → base_frame_` TF, and each
tick calls `Controller::tick()` which drives the `navoa::planner::Planner`.

| Direction | Topic | Type | Notes |
|---|---|---|---|
| sub | `/scan` | `sensor_msgs/LaserScan` | obstacle cloud (downsampled, range/angle filtered) |
| sub | `/NavOA_goal` | `geometry_msgs/PoseStamped` | remapped to `/split_goal` in production |
| sub | `/NavOA_waypoints` | `nav_msgs/Path` | waypoint list |
| sub | `/initial_path` | `nav_msgs/Path` | remapped to `/move_base/GlobalPlanner/plan` |
| sub | `/obstacle_points` | `sensor_msgs/PointCloud2` | optional depth obstacles |
| sub | `/external_cmd_vel`, `/external_control_enable` | Twist / Bool | external override |
| pub | `/NavOA_cmd_vel` | `geometry_msgs/Twist` | remapped to `/cmd_vel_tem` |
| pub | `/NavOA_plan` | `nav_msgs/Path` | last optimized trajectory |
| pub | `/NavOA_ref_state` | `nav_msgs/Path` | reference trajectory |
| pub | `/NavOA_initial_path` | `nav_msgs/Path` | generated initial path |
| pub | `/dune_point_markers`, `/nrmp_point_markers` | `MarkerArray` | obstacle slices used that round |
| pub | `/robot_marker` | `Marker` | robot footprint |
| pub | `/NavOA/ref_speed` | `Float32` | applied reference speed |
| pub | `/app_controller/button` (configurable) | `Int32MultiArray` | goal-timeout button events |
| srv | `~set_parameters` | `dynamic_reconfigure` | `ref_speed` at runtime |

Key parameters (private): `config_file`, `use_rknn`, `dune_rknn`, `dune_checkpoint`,
`rknn_target`, `rknn_core`, `ref_speed`, `map_frame` (default `odom`), `base_frame`
(default `base_link`), `lidar_frame`, `scan_range`, `scan_angle_range`,
`scan_downsample`, `control_rate`, `goal_tolerance`, `heading_align_*`,
`return_to_previous_goal_*`, `goal_timeout_button_*`, `use_depth_obstacles`.

The laser scan is transformed into the map frame with the **full 3-D quaternion** (not
just yaw) so an upside-down lidar mounting is preserved; the cloud is passed to the
planner as `(2, n)` x/y rows.

### 4.2 `vel_filter` — safety velocity filter

Sits between the upstream controller and the motors. Default topics:
`cmd_in_topic=/cmd_vel_tem` → `cmd_out_topic=/cmd_vel`. Safety features:

1. **Laser forward safety** with hysteresis latching (`front_center_angle`, `front_half_angle`).
2. **TOF virtual bumper** — front/left/right distances from `/tof/front`, `/tof/left`,
   `/tof/right` (replaces the older `/ultrasonic/*` topics), with stop/slow distances and
   lateral evasion.
3. **Auto-reverse** on a blocked front (`front_reverse_source` = `tof`, `scan2_xdist`, or
   `ultrasonic`; trigger distances + durations).
4. **Camscan bias / bumper** for transparent obstacles (`/camscan`).
5. Output clamps (`max_forward_speed`, `max_angular_speed`), deadbands, command timeout
   (publishes a single zero command once the input expires).

Debug output: `/vel_filter/debug` (`std_msgs/String`), consumed by
`vel_filter_debug_monitor`.

### 4.3 `path_segment_publisher` — waypoint + recovery monitor

Samples the global plan into waypoints and publishes the current one to `/split_goal`.
Also implements the navigation-progress recovery (see the separate
`NAVIGATION_RECOVERY_IMPROVEMENTS.md`):

- `segment_length` (1.5 m) spacing, `reach_tolerance` (0.5 m) for mid waypoints,
  `final_tolerance` (0.15 m) for the last.
- Progress monitor: `progress_timeout` (25 s) without `progress_distance` (0.2 m) →
  re-request a fresh global route via `/move_base_simple/goal` (no costmap clearing, so
  live obstacles survive).
- Empty-plan handling: `empty_plan_threshold` (3) → clear costmaps + re-plan.
- Publishes a **latched** status string on `/navoa/recovery_status`.

Topics: sub `/move_base_simple/goal`, `/move_base/cancel`, `/move_base/GlobalPlanner/plan`;
pub `/split_goal`, `/move_base_simple/goal` (replan), `/move_base/cancel`,
`/navoa/recovery_status`.

---

## 5. Core algorithm (C++)

The neural pipeline is a faithful port of the original Python modules:

```
Planner (navoa_planner)
  ├── initial path: line / curve sampling toward goal (interval, curve_style)
  ├── tracking: nearest index + arrival test (arrive_threshold / close_threshold)
  ├── nominal: integrate a nominal trajectory (ref state + control)
  └── PAN (pan_solver), iter_num rounds:
        ├── DUNE (dune_model): RKNN forward → mu, lambda, sorted obstacle points
        └── NRMP (nrmp_solver): risk-aware QP (OSQP) → v, w command
```

- **DUNE** (`dune_model.hpp`): an independent forward module. Input is the point-flow,
  rotation, obstacle points, and robot geometry tensors `G`/`h`; output is `mu`
  (edge/point), `lambda`, sorted points, and `min_distance`. On rknpu3 it calls
  `rknn3_init` / `rknn3_load_model_from_path` with a single NPU core (`RKNN3_NPU_CORE_0`).
- **NRMP** (`nrmp_solver.hpp`): an explicit quadratic program (`horizon=5`,
  `max_obstacles=10`) solved by statically-linked OSQP; returns `v`, `w` and a publish
  flag — `publish` is the only permission to use the command.
- **PAN** (`pan_solver.hpp`): alternates DUNE and NRMP for `iter_num` rounds with warm-start
  memory (`mem_s_/mem_u_/mem_mu_/mem_lam_`), producing the final velocity command.

Config structs and their defaults live in `navoa_config.hpp` (`PlanConfig`),
`navoa_planner.hpp` (`planner::Config`), and `pan_solver.hpp` (`pan::Config`).

---

## 6. RKNN backends & model files

The DUNE model runs on the Rockchip NPU. Backend is selected at **build time** by the
`RKNN_BACKEND` CMake cache variable (default `rknpu3`), driven by
`device_profile.sh` (`DEVICE=rk3572` by default):

| Backend | Board | Source file | Runtime lib |
|---|---|---|---|
| `rknpu3` | RK3572 | `dune_model_rknn3.cpp` | `tools/thirdparty/rknn3/Linux/aarch64/librknn3_api.so` |
| `rknpu2` | RK3588 | `dune_model.cpp` | `/usr/lib/librknnrt.so` |

Model/weight files live in `example/gazebo_limo/pretrain_limo/`:

| File | Backend | Size |
|---|---|---|
| `model_5000_obs_point_net_rk3572_v104_fp16.rknn` | rknpu3 | ~24 KB |
| `model_5000_obs_point_net_rk3572_v104_fp16.weight` | rknpu3 (must sit next to the `.rknn`) | ~18 KB |
| `model_5000_quant.rknn` | rknpu2 | ~6.6 MB |
| `model_5000_noquant.rknn` | rknpu2 | ~5.6 MB |
| `model_5000.pth` | PyTorch (training / `use_rknn=false`) | ~24 KB |

The launch file resolves the model via `$(optenv NAV_RKNN_MODEL ...)`, and the RKNN3
loader derives the `.weight` path by swapping the `.rknn` extension — the two files must
stay co-located. The `use_rknn=false` path loads `dune_checkpoint` (`.pth`) instead.

---

## 7. Planner configuration (`NavOA_planner_limo.yaml`)

The planner config (`config_file` param, default
`example/gazebo_limo/config/NavOA_planner_limo.yaml`) holds the DUNE/PAN/NRMP parameters.
Override order (`navoa_config.hpp`):

1. `~config_file` YAML is **required**.
2. The ROS `pan` dictionary replaces the YAML `pan` section.
3. `~ref_speed` overrides the YAML speed when present.
4. `dynamic_reconfigure` starts from its cfg default `0.1`, copies `~ref_speed`, clamps to
   `[0, 5]`, and that value is final.

```yaml
receding: 5                # horizon
step_time: 0.3             # dt
ref_speed: 1.5             # overridden at runtime
collision_threshold: -1
robot: { kinematics: diff, max_speed: [0.5, 1.0], max_acce: [0.5, 0.5], length: 0.20, width: 0.30 }
ipath: { interval: 0.09, curve_style: line, loop: false, arrive_threshold: 0.3,
         close_threshold: 0.1, arrive_index_threshold: 3, ind_range: 30, max_tracking_distance: 1.0 }
pan:  { iter_num: 2, dune_max_num: 100, nrmp_max_num: 10, iter_threshold: 0.1 }
adjust: { q_s: 0.35, p_u: 2.5, eta: 15, d_max: 0.10, d_min: 0.03 }
```

`dynamic_reconfigure` (`cfg/RefSpeed.cfg`) exposes `ref_speed` (0.0–5.0) at runtime on the
`NavOA_node` private namespace.

---

## 8. Launch configurations (current)

| Launch file | What it starts |
|---|---|
| `launch/navoa_nav_only.launch` | `move_base` (global planner + costmaps) + includes `NavOA_gazebo_limo.launch` (navoa controller, `vel_filter`, `path_segment_publisher`). **External localization** (Cartographer/SLAM) and sensor drivers start separately. |
| `example/gazebo_limo/launch/NavOA_gazebo_limo.launch` | `path_segment_publisher`, `vel_filter`, `navoa_node` (the controller), optional goal-timeout handling. |
| `launch/local_avoidance_only.launch` | `lidar_ros` + `vel_filter` (no map/goal) + optional teleop + debug monitor. |
| `launch/bot_runner.launch` | `velocity_subscriber` (direct `/cmd_vel` → motor). |
| `launch/teleop_bridge.launch` | `teleop_bridge`. |
| `example/gazebo_limo/launch/global_planner.launch` | `move_base` + costmaps standalone. |

> The previously documented `data_logger.launch`, `localization_recovery.launch`,
> `slam_toolbox_navoa.launch`, `hector_map_amcl.launch`, `velocity_subscriber.launch` and
> `voice_nav.launch` no longer exist. `localization_recovery`, `map_control`,
> `map_odom_freezer`, `voice_goal_router` and `data_logger` survive only as **executables**
> that are not referenced by any current launch file.

### Production topic wiring

In `navoa_nav_only.launch` / `NavOA_gazebo_limo.launch`, the NavOA node is remapped so
that `vel_filter` is the sole writer to `/cmd_vel`:

```
move_base/GlobalPlanner/plan ──► /initial_path ──► navoa_node
move_base/GlobalPlanner/plan ──► path_segment_publisher ──► /split_goal ──► /NavOA_goal
navoa_node /NavOA_cmd_vel ──► /cmd_vel_tem ──► vel_filter ──► /cmd_vel ──► motor
```

---

## 9. Dependencies

**Build (non-ROS, see `prerequisite.txt` for versions):**
- OSQP 1.0.0 (statically linked; headers/lib vendored under `tools/thirdparty/osqp`)
- RKNN runtime — `librknn3_api.so` (rknpu3, vendored) or `/usr/lib/librknnrt.so` (rknpu2)
- Boost (`system`), Threads

**ROS (build):** `roscpp rospy std_msgs geometry_msgs nav_msgs sensor_msgs
visualization_msgs std_srvs actionlib_msgs tf tf2_ros tf2_geometry_msgs rosgraph_msgs
cartographer_ros_msgs dynamic_reconfigure`.

**Runtime system resources** (device nodes, permissions, NPU) are documented separately in
`SYSTEM_REQUIREMENTS.md`.

---

## 10. Topics quick reference

| Topic | Type | Producer | Consumer |
|---|---|---|---|
| `/scan` | LaserScan | lidar_ros | navoa_node, vel_filter, move_base |
| `/tof/front` `/tof/left` `/tof/right` | Float32 | tof_ros | vel_filter |
| `/split_goal` | PoseStamped | path_segment_publisher | navoa_node |
| `/move_base/GlobalPlanner/plan` | Path | move_base | navoa_node, path_segment_publisher |
| `/cmd_vel_tem` | Twist | navoa_node | vel_filter |
| `/cmd_vel` | Twist | vel_filter | velocity_subscriber / serial bridge |
| `/NavOA_cmd_vel` | Twist | navoa_node (remapped to `/cmd_vel_tem`) | — |
| `/NavOA_plan`, `/NavOA_ref_state`, `/NavOA_initial_path` | Path | navoa_node | RViz |
| `/dune_point_markers`, `/nrmp_point_markers` | MarkerArray | navoa_node | RViz |
| `/navoa/recovery_status` | String (latched) | path_segment_publisher | diagnostics |
| `/vel_filter/debug` | String | vel_filter | vel_filter_debug_monitor |
