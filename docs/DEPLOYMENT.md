# Deployment

## Environment

- aarch64, Ubuntu 20.04, ROS Noetic.
- No Conda environment is required to run the candidate.
- System libraries: Ceres 1.14, PCL 1.10, Lua 5.3, protobuf, glog, gflags, Boost 1.71, OpenCV 4.2.0 for `marl_mapping`.
- RKNN runtime is the existing `/lib/librknnrt.so` (API 2.3.2). Do not replace it.
- OSQP 1.0 is linked statically into NavOA. The header and static library are built from the Apache-2.0 OSQP 1.0.0 sources with CMake 3.18 or newer. They are not stored in Git.
- The RKNN C header comes from RKNN Toolkit2 2.3.2. `rknn_api.h` is Rockchip proprietary and is not in Git.

## Build outline

1. Install ROS Noetic and the system libraries above.
2. Build OSQP 1.0 static and point `NavOA_ros` CMake at that install.
3. Provide `rknn_api.h` to the same CMake file. The candidate already records those path changes.
4. Reuse an ARM64 Cartographer and RF2O install that matches the Lua files in `deploy/cpp_candidate_config/lua`. `map_builder.lua` SHA-256 is `bbbaa4df8802862fd465c1b0db6b81d7dedd0d58e255c9fbbb77b11c27b4061e`.
5. `catkin` install into a new prefix. Do not overwrite `release_v2_arm64`.

The checked candidate prefix contains `setup.bash`, `lib/<package>/<node>`, `share/<package>/launch`, and `share/cartographer_ros/configuration_files`.

## Maps

`localization.launch` reads `NAV_MAP_DIR` (default `/opt/robit/maps/meeting_room`) and expects `nav.pbstream`, `nav.yaml`, and the PGM named by `image:`. `check_map_files` fails the launch when one is missing.

A historical trio exists in the old tree and can be loaded by this Cartographer build. It is not confirmed as the current site and is not installed into `/opt/robit`. `navctl` will not treat it as confirmed unless `MAP_CONFIRMED=1` is set by a person after they choose the file.

## Lidar

`nvilidar_ros` `lidar.launch` uses `/dev/ttyACM0`, baud 512000, frame `laser_frame`, and the default `/scan` topic. The device node is not assumed to exist. `navctl doctor` reports WARN when it is missing and does not open it.

## Check and rollback

From the candidate directory:

```bash
sha256sum -c MANIFEST.sha256
```

The last recorded result was 500 of 500 OK. To roll back, point `NAV_RELEASE` at `NavOA_ws/release_v2_arm64` and accept that this older tree has no `nvilidar_ros` and still remaps localization to `/SMX/Odom_flat`. Do not delete either tree.
