# NavOA — System-Level Requirements (for System Engineer)

This document lists everything the NavOA navigation runtime needs **from the system /
board / OS** that is **not** shipped inside the application package and **not** a ROS
package (ROS is installed separately by the software team). It covers device nodes,
kernel drivers, udev rules, permissions, filesystem paths, model/data files, and
environment resources.

Target board: **RK3572 (aarch64)**. A sibling target **RK3588** is supported via a
single switch (`src/NavOA_ros/device_profile.sh`, `DEVICE=rk3572` is the default).

---

## 1. NPU / RKNN (Rockchip neural-network accelerator)

The navigation planner (`navoa_node`, `dune_model_rknn3.cpp`) runs a DUNE model on the
RK3572 NPU. This is the single hard dependency that **cannot** be packed by the software
team — the kernel-side driver belongs to the board BSP.

| Item | Requirement | Notes |
|---|---|---|
| NPU device node | `/dev/rknpu3` must exist and be readable/writable by the run user | Created by the board's BSP/kernel, **not** in the repo |
| Kernel driver | RKNPU3 kernel driver compiled into the BSP kernel | Rockchip proprietary; must be present in the deployed kernel image |
| User-space runtime libs | `librknn3_api.so`, `librknn3_api_native.so`, `librknn3_api_rkcp.so` in `/usr/lib` (or on `LD_LIBRARY_PATH`) | The repo vendors copies under `tools/thirdparty/`, but at runtime the loader must resolve them from a system path |
| User/group | Run user must be a member of the **`rknpu`** group | Otherwise `rknn3_init()` fails even with the node present |
| NPU core | Single NPU core is used (`RKNN3_NPU_CORE_0`, core mask `0x1`) | No special config needed, but confirm NPU0 is enabled in DTB |

> **RK3588 fallback** (if `DEVICE=rk3588`): uses `/dev/rknpu2`-class driver and the
> system library `/usr/lib/librknnrt.so` (Rockchip RKNN2 runtime). Confirm which board
> is the actual target; the default is RK3572.

---

## 2. Serial ports (UART) — sensor & motor wiring

The sensor/motor drivers open Rockchip SoC UARTs directly (`/dev/ttyS*`). Each port is
hard-wired to a specific peripheral. **The run user needs read/write permission on every
one of these.** Currently the repo's `port.sh` brute-forces this with
`sudo chmod 777 /dev/ttyS*` — this should be replaced by a proper udev rule / group
membership (see §4).

| Port | Peripheral | Baud | Source |
|---|---|---|---|
| `/dev/ttyS1` | Motor cmd/IMU bridge (`serial_cmd_vel_imu_bridge`) | 460800 | `src/NavOA_ros/src/serial_cmd_vel_imu_bridge.cpp` |
| `/dev/ttyS2` | **LiDAR** (`lidar_ros`, active sensor stack) | 230400 | `src/lidar_ros/launch/lidar.launch` |
| `/dev/ttyS3` | Ultrasonic (left) | 115200 | `src/NavOA_ros/src/multi_ultrasonic_scan.cpp` |
| `/dev/ttyS4` | **IMU** (also LiDAR in the alternate `camera_imu_lidar.launch`) | 230400 | `src/runner/launch/camera_imu_lidar.launch`, `src/NavOA_ros/real_robot_cmd/imu_controller_origin.py` |
| `/dev/ttyS7` | Motor velocity command (`velocity_subscriber`), ultrasonic (right) | — / 115200 | `src/NavOA_ros/src/velocity_subscriber.cpp`, `multi_ultrasonic_scan.cpp` |
| `/dev/ttyS*` | Front-ultrasonic wildcard (currently disabled by empty string) | 115200 | `multi_ultrasonic_scan.cpp` |

All UARTs are configured **8N1** (8 data bits, no parity, 1 stop bit). Baud rates above
are the driver defaults; they must match the physical sensor/motor wiring.

---

## 3. Custom character device — TOF sensor (M8001)

The 6-channel time-of-flight (TOF) sensor is read through a **custom kernel character
device**, not a UART.

| Item | Requirement |
|---|---|
| Device node | `/dev/robit-m8001` must exist |
| Kernel driver | The "RK3572 M8001" character driver must be provided by the board BSP (the app only opens it `O_RDONLY` and reads fixed-size scan frames) |
| Permission | Run user needs read access (currently `chmod 777`) |

> This is the second kernel driver the software package **cannot** ship. If the M8001
> driver is not in the deployed kernel, the TOF-based obstacle/reverse functions
> (`/tof/*` topics, front-reverse, left/right avoidance) will not work.

---

## 4. USB depth camera (HP60C / Angstrong) — udev rules

The depth camera (`ascamera` node, HP60C) is enumerated over USB (libusb). It requires a
udev rule so the run user can access the device. The repo already contains the vendor
rules at `src/ascam_ws/src/ascamera/scripts/angstrong-camera.rules`; they must be
installed system-side:

- Copy `angstrong-camera.rules` → `/etc/udev/rules.d/` and run
  `udevadm control --reload-rules && udevadm trigger`.
- Relevant entry for the **HP60C**: `idVendor=3482, idProduct=6723` (plus several other
  Angstrong models, e.g. `0c45:636b`, `0c45:636d`, `3482:7723`, etc.).
- The rule sets `MODE="0666"`; alternatively restrict to a `video`/custom group and add
  the run user to it.
- `/dev/video3` is referenced in `port.sh` but currently **commented out** (the HP60C
  uses libusb, not V4L2). Keep it in mind only if a V4L2 camera is ever added.

---

## 5. Permissions & user/group summary

The run user (the one executing the systemd service / launch scripts) must have:

| Access | How to grant |
|---|---|
| `/dev/ttyS1,2,3,4,7` (+ `ttyS*`) | Add user to `dialout` group (preferred) **or** udev rule with `MODE`/`GROUP` |
| `/dev/robit-m8001` | udev rule (preferred) **or** group/chmod |
| `/dev/rknpu3` | Add user to `rknpu` group |
| USB camera devices | udev rule (see §4) |
| Map/model directories | Read access (see §6); write access where maps are saved |
| Install dir `/data/app/nav` | Execute for binaries/scripts, read for data files |

> **Privilege model note:** the packaged systemd unit (`packaging/robit-nav.service`)
> declares **no `User=`**, so systemd runs it as **root** by default (root bypasses all of
> the above). If the service is switched to a non-root user, every item in this table
> becomes mandatory. `port.sh` currently hardcodes a `sudo` password (`123456`) — replace
> this with group membership + udev rules in production.

---

## 6. Filesystem paths

### 6.1 Install / deploy path

- `/data/app/nav` — the Debian package (`robit_nav_1.0.0_arm64.deb`) installs here
  (OTA-updateable userdata partition). The systemd unit points at
  `/data/app/nav/run_robit_nav.sh`. This partition must be **writable and executable**
  (`noexec` mount must not be used).

### 6.2 Read-only data (must be present, but shipped with the package)

- Maps (Cartographer + `map_server`):
  - `cartographer_ros/map/humanoid1.yaml`, `.pgm`, `.pbstream`
  - `cartographer_ros/map/meeting_room/*`
  - Source location: `src/carto_ws/src/cartographer_ros/cartographer_ros/map/`
- RKNN model + weight:
  - `NavOA_ros/example/gazebo_limo/pretrain_limo/model_5000_obs_point_net_rk3572_v104_fp16.rknn` (+ sibling `.weight`)
  - (RK3588: `model_5000_quant.rknn` / `model_5000_noquant.rknn`)
- Cartographer Lua configs: `cartographer_ros/configuration_files/*.lua`

### 6.3 Write paths (need write permission)

- Map saving (`map_server map_saver`, Cartographer `write_state`) writes `.pbstream` /
  `.pgm` / `.yaml` into the map directory (historically
  `/userdata/humanoid_slamNav/NavOA_ws/src/carto_ws/.../map/`). The save directory must
  be writable by the run user.
- `/tmp` — Cartographer guard nodes write a process trace there
  (`/tmp/guard_process_trace`); motor/IMU test binaries also use `/tmp`.

---

## 7. Model & data files that cannot be bundled into a single binary

These are data payloads that must remain as **separate files on disk at runtime** and
must stay co-located:

| File | Size | Why it must stay external |
|---|---|---|
| `model_5000_obs_point_net_rk3572_v104_fp16.rknn` | ~24 KB | Loaded at runtime via `rknn3_load_model_from_path` |
| `model_5000_obs_point_net_rk3572_v104_fp16.weight` | ~18 KB | **Must sit in the same directory** as the `.rknn` — the loader derives the weight path by swapping `.rknn` → `.weight` |
| `model_5000_quant.rknn` (RK3588) | ~6.6 MB | RKNN2 model |
| `model_5000_noquant.rknn` (RK3588) | ~5.6 MB | RKNN2 model |
| `*.pbstream` (Cartographer state) | variable (can be tens of MB) | Localization loads it; saving writes it |
| `*.pgm` + `*.yaml` (occupancy maps) | variable | `map_server` loads them |

The model + weight are committed in the source tree and installed into the package; they
must not be split across directories or the NPU planner fails to initialize.

---

## 8. Environment resources

- `LD_LIBRARY_PATH`: at runtime the RKNN3 `.so` files must be resolvable (see §1), and
  the Cartographer/ROS system libs are expected under `/opt/ros/noetic/lib` (the packaged
  wrapper `packaging/run_robit_nav.sh` sets this — ROS itself is installed by the
  software team).
- **NPU core affinity**: the planner binds to NPU core 0 only (`core_mask=0x1`).
- **Network ports** (for interop, not device access):
  - `11311` — ROS master
  - `9090` — `rosbridge_websocket` (external/app controller)
  - `5900` — x11vnc (optional, `x11vnc.service`)
- **Display**: `DISPLAY=:0` is used for RViz / visualization (optional for headless nav).

---

## 9. Action checklist for the system engineer

1. Confirm the deployed kernel includes the **RKNPU3 driver** (`/dev/rknpu3`) and the
   **M8001 TOF character driver** (`/dev/robit-m8001`).
2. Install the RKNN3 user-space libraries (`librknn3_api.so`, `librknn3_api_native.so`,
   `librknn3_api_rkcp.so`) into `/usr/lib`.
3. Create an `rknpu` group and add the runtime user to `rknpu` and `dialout`.
4. Install the Angstrong camera udev rule to `/etc/udev/rules.d/` and reload udev.
5. Add a udev rule (or use `dialout`) for `/dev/ttyS1,2,3,4,7` and `/dev/robit-m8001`
   instead of the current `chmod 777` in `port.sh`.
6. Ensure `/data/app/nav` is on a writable + executable (non-`noexec`) partition.
7. Ensure the map-save directory is writable by the runtime user.
8. Decide the service privilege model (root vs non-root) and remove the hardcoded
   `sudo` password `123456` from `port.sh`.
