# Test record

Isolated software tests are not on-robot acceptance. The robot has no legs. Lidar communication, site localization, chassis motion, and the hardware e-stop were not tested.

| Item | Result | Evidence |
| --- | --- | --- |
| ARM64 C++ Release build | PASS | `release_v2_arm64` and the lidar candidate exist and resolve under ROS Noetic. |
| NavOA planning without Conda | PASS | Private master, 366 finite twists in 8 seconds, RKNN enabled, OSQP static. Output topic was `/isolated/navoa_cmd`. |
| RKNN load | PASS | Runtime API string 2.3.2 from `/lib/librknnrt.so`. Header was not committed. |
| OSQP | PASS | Static link, no `libosqp.so` dependency. |
| Runner start/stop | PASS | Fake child started and stopped. `pkill` was logged and not executed. |
| Serial PTY | PASS | EIO after peer close, 0.5 s zero frame, disable frame on SIGINT. `write()` is not a chassis acknowledgement. |
| RF2O to Cartographer | PASS | `/odom_rf2o` at 10 Hz, one TF publisher for `odom` to `base_footprint`, trajectory 0 ACTIVE. Fake scan only. |
| Lua without the old workspace | PASS | Includes resolved inside the candidate. `devel_isolated` count in that log was 0. |
| Historical `nav.pbstream` load | PASS as file load only | Trajectory 0 FROZEN and trajectory 1 ACTIVE. Not a site localization. |
| MANIFEST.sha256 | PASS | 500 of 500 OK on the candidate. |
| Real lidar `/dev/ttyACM0` | NOT TESTED | Device node absent. No serial open. |
| Site map identity | NOT TESTED | Historical `nav.*` was not confirmed. |
| Chassis timeout stop and e-stop | NOT TESTED | Needs the chassis owner. The body has no legs. |
| On-robot navigation | NOT TESTED | Motion is disabled. |
