# One coherent six-channel M8001 scan.
Header header            # ROS reception time
uint16 sequence          # low 16 bits of the M8001 sequence
uint32 scan_id            # low 32 bits of the M8001 sequence
uint32 scan_ms            # low 32 bits of published_ns / 1e6
uint8  channel_count      # always 6
tof_ros/TofSample[] samples
