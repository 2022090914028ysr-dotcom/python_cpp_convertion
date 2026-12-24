# ROS interfaces

Taken from the candidate launches and the C++ sources. This is not a promise about the removed legs.

## Topics

| Name | Type | Who |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | `nvilidar_node` when a lidar is running. Frame `laser_frame`. |
| `/odom_rf2o` | `nav_msgs/Odometry` | RF2O. `frame_id=odom`, `child_frame_id=base_footprint` in the candidate sensor launch. |
| `/odom` | `nav_msgs/Odometry` | Not published by the candidate sensor chain. Mapping and localization remap Cartographer's `odom` input to `/odom_rf2o`. |
| `/SMX/Odom_flat` | `nav_msgs/Odometry` | Historical flattened leg odometry from `leg_odom_footprint_broadcaster.py`, fed by `SMX/Odom`. Not published on this body. |
| `/NavOA_cmd_vel` | `geometry_msgs/Twist` | `navoa_node`. `planning-test` remaps it to `/isolated/navoa_cmd`. |
| `/cmd_vel` | `geometry_msgs/Twist` | `navoa_nav_only.launch` lets `vel_filter` write this. `navctl` does not start that launch. |
| `/NavOA_goal` | `geometry_msgs/PoseStamped` | Input to `navoa_node`. |
| `/scan` input | | Also subscribed by Cartographer via remap and by RF2O `laser_scan_topic`. |

## TF

- RF2O, when `publish_tf` is true: `odom` to `base_footprint`.
- Static in `sensors.launch`: `base_footprint` to `base_link` (z 0.45) and `base_footprint` to `imu_link`.
- `lidar.launch`: `base_link` to `laser_frame` (z 0.3).
- Cartographer `livox_2d.lua`: `tracking_frame=base_footprint`, `published_frame=odom`, `odom_frame=odom`, `provide_odom_frame=false`, `use_odometry=true`, one laser. It publishes `map` to `odom`.

The localization Lua includes `robitBot.lua` and sets the same odometry and published-frame flags, plus a pure-localization trimmer. Using RF2O here matches the message type and frames of `/SMX/Odom_flat`. It does not match the leg-odometry kinematics, and this body has no leg feedback. Localization accuracy is not equivalent and has not been measured.

## Services

Cartographer, once the node is up: `/start_trajectory`, `/finish_trajectory`, `/get_trajectory_states`, `/write_state`. `runner_manager` calls these from `/runner/command`. `navctl` does not start `runner_manager`.

## Parameters

- Lidar: `serialport_name=/dev/ttyACM0`, `serialport_baud=512000`, `frame_id=laser_frame`.
- RF2O: `odom_topic=/odom_rf2o`, `publish_tf=true` and `base_frame_id=base_footprint` only on the candidate sensor include.
- Map: `NAV_MAP_DIR`, files `nav.pbstream` and `nav.yaml`.
- NavOA planning test: `use_rknn=true`, `dune_rknn` points at `model_5000_quant.rknn`.
