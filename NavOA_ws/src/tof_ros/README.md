# tof_ros

ROS node for six-channel TOF scans supplied by the RK3572 M8001 driver. The
node reads fixed-size records from `/dev/robit-m8001`; it does not open or
configure a UART and does not communicate with the older MCU protocol.

## Topics

| Topic | Type | Meaning |
| --- | --- | --- |
| `/tof/scan` | `tof_ros/TofScan` | Every coherent scan, including validity, timestamps, counters, errors, stage and driver flags |
| `/tof/ch1` … `/tof/ch6` | `tof_ros/TofSample` | Per-channel distance sample |
| `/tof/group` | `tof_ros/TofGroup` | Channel-ordered snapshot, throttled by `group_interval` |
| `/tof/front` | `std_msgs/Float32` | Minimum valid front distance in metres |
| `/tof/upright` | `std_msgs/Float32` | Valid ch4 distance in metres |
| `/tof/left` | `std_msgs/Float32` | Valid ch1 distance in metres |
| `/tof/right` | `std_msgs/Float32` | Valid ch5 distance in metres |

`/tof/scan` is the authoritative debugging topic. Channel indices are
1-based. The driver reports I2C controller assignments `2,2,1,1,8,8` for
channels 1 through 6. Stage values are `0=OK`, `1=VENDOR`, `2=START`,
`3=READ`, and `4=STOP`. Driver flag bits are `0=timed read`, `1=checksum
status`, `2=retry wait`, and `3=vendor value valid`.

The distance topics preserve the existing consumer interface: ch2, ch3 and ch6
form the default front group; ch1 is left; ch4 is upright; ch5 is right.
Only channels marked valid by the driver, with `distance_raw > 0` and
`confidence >= confidence_min`, contribute. A group topic is not published if
none of its channels has a qualifying sample in the current scan. Invalid
per-channel samples are zeroed in the legacy `TofSample` topics; subscribe to
`/tof/scan` to distinguish invalid data and inspect its error details.

The legacy `TofGroup` sequence and scan identifiers are 16-bit and 32-bit
fields, respectively. Use `/tof/scan.scan_id` for the driver's full 64-bit scan
sequence. `started_ns`, `published_ns`, and channel `sample_ns` are driver
timestamps in nanoseconds. `TofGroup.scan_ms` is the low 32 bits of
`published_ns / 1e6`.

## Device record

The device returns one 224-byte little-endian record per read:

* Header (32 bytes): `uint32 version`, `uint32 valid_mask`,
  `uint64 sequence`, `uint64 started_ns`, `uint64 published_ns`.
* Six channel records (32 bytes each): `uint64 sample_ns`, `int32 error`,
  `uint32 good_count`, `uint32 error_count`, `uint16 distance`, `uint16 peak`,
  five `uint8` values (`confidence`, `checksum`, `stage`, `flags`, `vendor`),
  then 3 padding bytes.

Version 1 and exactly six channels are required by this record format. The
channel validity bit is `(valid_mask & (1 << (channel - 1)))`.

## Parameters

| Name | Type | Default | Meaning |
| --- | --- | --- | --- |
| `device` | string | `/dev/robit-m8001` | M8001 driver character device |
| `front_channels` | int[] | `[2,3,6]` | Channel numbers included in `/tof/front` |
| `scale` | double | `0.001` | Convert raw millimetres to metres |
| `confidence_min` | int | `30` | Minimum confidence for grouped distance topics |
| `group_interval` | double | `0.1` | Minimum seconds between `/tof/group` messages |
| `frame_id` | string | `""` | Header frame id for scan and group messages |

## Build and run

This workspace uses `catkin_make_isolated --use-ninja`. ROS Noetic message
generation needs the system Python interpreter:

```bash
cd /userdata/humanoid_slamNav/NavOA_ws
catkin_make_isolated --use-ninja --pkg tof_ros \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel_isolated/tof_ros/setup.bash
roslaunch tof_ros tof_driver.launch
```

Override the device if needed:

```bash
roslaunch tof_ros tof_driver.launch device:=/dev/robit-m8001
```

For diagnostics:

```bash
rostopic echo /tof/scan
rostopic echo /tof/front
```

## Tests

The record decoder and the older protocol/group helpers have hardware-free
tests. After building:

```bash
./devel_isolated/tof_ros/lib/tof_ros/test_m8001
./devel_isolated/tof_ros/lib/tof_ros/test_protocol
./devel_isolated/tof_ros/lib/tof_ros/test_group
```

The protocol codec and serial drivers remain in the package for the older MCU
tools, but `tof_driver_node` links only the M8001 character-device reader.
