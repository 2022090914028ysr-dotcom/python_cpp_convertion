# Operations

`scripts/navctl` reads `config/navctl.conf`. `NAV_RELEASE_OVERRIDE` and `NAVCTL_CONFIG` replace the file values for one command. It sources ROS Noetic and the selected Release. It does not activate Conda.

## Commands

```bash
./scripts/navctl doctor
./scripts/navctl list
./scripts/navctl status
./scripts/navctl logs
./scripts/navctl logs --follow
./scripts/navctl start planning-test
./scripts/navctl start rf2o
./scripts/navctl start cartographer
./scripts/navctl stop
```

`start lidar`, `start mapping`, and `start localization` are implemented as refusals. Mapping and localization include `lidar.launch`, which opens the lidar serial port. Localization also needs a person to set `MAP_CONFIRMED=1`. `start navigation` and `start navoa` are refusals: the body has no legs, and `navoa_nav_only.launch` writes `/cmd_vel`.

`planning-test` starts a private roscore on port 11521, static TF, a fake `/scan`, and `navoa_node` with `/NavOA_cmd_vel` remapped to `/isolated/navoa_cmd`. A live process is not by itself a successful plan; check that topic before trusting the run.

`start rf2o` and `start cartographer` do not open a serial port. They warn that `/scan` is absent unless some other publisher exists on that private master.

## Stop and signals

`stop` sends SIGINT to the process group recorded in the session pid file, then to the private roscore and the fake-scan pid if this script started them. It does not use `pkill` or `killall`. A second `start` fails while the pid is alive. A dead pid is treated as stopped.

Logs go to `LOG_DIR/session.log` and include the time, mode, launch path, Release, and master URI. Do not put passwords or keys in that directory.

## Failures

- Release path wrong: `doctor` and `start` print `Release setup.bash not found` and do not launch.
- Lidar missing: `doctor` prints WARN. `start lidar` and `start mapping` print FAIL and do not open a port.
- Map missing or unconfirmed: `doctor` prints WARN. `start localization` prints FAIL.
- Port 11521 busy: `start` stops instead of joining another master.
- TF: candidate mapping expects `odom` to `base_footprint` from RF2O, then static `base_footprint` to `base_link` and `base_link` to `laser_frame`. Two parents for `base_footprint` means a second odometry node was started. Stop the navctl session before starting anything else.
