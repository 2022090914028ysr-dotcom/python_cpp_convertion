# Robit C++ navigation

Python navigation nodes used on the RK3588 robot have been moved to C++ for the current business path: NavOA planning, the runner, and the Cartographer/RF2O launch chain. The candidate install is an ARM64 ROS Noetic tree. It does not require Conda.

The robot on robit205 currently has the body, lidar mount, computer, and battery. Both legs have been removed. It cannot walk, and this repository does not enable chassis motion.

## Nodes

- `navoa_node` plans a velocity from `/scan`, `/NavOA_goal`, and TF. The planning test remaps its output to `/isolated/navoa_cmd`.
- `rf2o_laser_odometry_node` publishes `/odom_rf2o` and, in the candidate sensor launch, TF `odom` to `base_footprint`.
- `cartographer_node` builds or loads a map. Mapping uses `livox_2d.lua`. Localization uses `livox_2d_localization_fast_reloc.lua` and subscribes to `/odom_rf2o`.
- `nvilidar_node` is configured for `/dev/ttyACM0` at 512000 baud and frame `laser_frame`. That device is not present and has not been opened.
- `runner_manager` switches modes on an already running Cartographer. `navctl` does not start it, because `full.launch` also starts the lidar and can reach the chassis path.

## Layout

- `NavOA_ws/src` — C++ sources and the original Python launches. The Python launches are left unchanged.
- `NavOA_ws/release_v2_arm64` — earlier verified install. Do not overwrite it.
- `NavOA_ws/release_v2_arm64_lidar_candidate` — candidate install used by `config/navctl.conf`.
- `deploy/cpp_candidate_config` — launch and Lua copies recorded for the candidate.
- `scripts/navctl` — operator entry point.
- `docs/` — deployment, operations, interfaces, and the test record.

## Start here

```bash
./scripts/navctl doctor
./scripts/navctl start planning-test
./scripts/navctl status
./scripts/navctl logs
./scripts/navctl stop
```

`planning-test` is the only mode that is safe on the legless body. Mapping and localization launches include the lidar driver, so `navctl` refuses them while `/dev/ttyACM0` is absent. `start navigation` is unsupported and cannot be turned on with a flag.

## Git

Branch `python-cpp-migration` is pushed to `root@192.168.100.245:ada/python_cpp_convertion.git`. The earlier pushed commit is `8ed3b77c`. Isolated software tests passed. Real lidar communication, site localization, and chassis motion have not.

See `docs/OPERATIONS.md` and `docs/TEST_REPORT.md`.
