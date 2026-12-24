# A coherent six-channel scan returned by /dev/robit-m8001.
std_msgs/Header header
uint64 scan_id
uint64 started_ns
uint64 published_ns
uint32 valid_mask
bool ok
bool missed_scans_valid
uint64 missed_scans
tof_ros/TofChannel[] channels
