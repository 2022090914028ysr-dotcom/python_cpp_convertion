# C++ navigation migration — build and isolated-test notes

This commit records the Python-to-C++ migration source and the launch/Lua
configuration used by `NavOA_ws/release_v2_arm64_lidar_candidate`.

The compiled ARM64 install tree is not in Git. It is about 61 MB and 500
files, including Cartographer and RF2O binaries. No Gitea Release attachment
or Git LFS remote was available from this machine, so that archive is not
uploaded.

Hardware motion acceptance has not been done. The tests below used a private
ROS master, a fake laser scan, and a PTY. They did not drive the chassis.

## Reproduce the source build

- ROS Noetic on aarch64.
- System CMake 3.16 cannot build OSQP 1.0. Use CMake >= 3.18.
- OSQP 1.0.0, Apache-2.0. Build the static library and point
  `NavOA_ros` CMake at `libosqpstatic.a` and the OSQP headers.
  Do not commit the OSQP build tree.
- RKNN C API header from RKNN Toolkit2 2.3.2. `rknn_api.h` is Rockchip
  proprietary and is not in this repository. Runtime is the system library
  `/lib/librknnrt.so`, API string 2.3.2. Do not replace that system library.
- Cartographer and RF2O binaries were reused from an existing ARM64 install.
  The five base Lua files in `lua/` were copied from that same install.
  `map_builder.lua` SHA-256:
  `bbbaa4df8802862fd465c1b0db6b81d7dedd0d58e255c9fbbb77b11c27b4061e`.
- OpenCV for `marl_mapping` must be 4.2.0. Other system libraries: Ceres
  1.14, PCL 1.10, Lua 5.3, protobuf, glog, gflags, Boost 1.71.

## Deploy config in this directory

- `launch/`: candidate `sensors`, `mapping`, `localization`, `full`,
  `auto_mapping`, and the RF2O launch arguments.
- RF2O publishes `/odom_rf2o` and TF `odom` to `base_footprint`.
- Mapping and localization Cartographer nodes remap `odom` to `/odom_rf2o`.
- `/SMX/Odom_flat` remains the historical flattened leg-odometry topic.
  This candidate has no leg publisher, so localization uses RF2O.
  That is laser odometry, not leg fusion.
- `NAV_MAP_DIR` defaults to `/opt/robit/maps/meeting_room` and must contain
  `nav.pbstream`, `nav.yaml`, and the PGM named by `image:`.
  No site map was selected.
- `scripts/check_map_files` checks those files before localization starts.
- `nvilidar_ros` 1.0.1 is a separate package. `lidar.launch` uses
  `/dev/ttyACM0` at 512000 and frame `laser_frame`. The device was not opened.

## Isolated results already recorded

- NavOA planned without Conda: 366 finite commands in 8 seconds on a private
  master, RKNN model loaded, OSQP linked statically.
- Runner started and stopped a fake child process.
- Serial PTY tests covered EIO, a 0.5 s zero-speed write, and a disable frame.
  A successful `write()` is not a chassis acknowledgement.
- Mapping mode: Cartographer trajectory 0 reached ACTIVE with RF2O at 10 Hz.
- Localization Lua loaded from the candidate tree with no old workspace on
  `ROS_PACKAGE_PATH`. No pbstream was loaded, so localization is not accepted.

## Still required before robot motion

- A confirmed site map.
- A real lidar check on the configured serial device.
- Chassis owner confirmation of communication-timeout stop and a hardware
  e-stop. Firmware timeout behavior is not proven in this repository.
