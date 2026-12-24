# One channel from an RK3572 M8001 driver scan.
uint8 channel
uint8 i2c_controller
bool valid
uint64 sample_ns
uint16 distance_raw
uint8 confidence
uint16 peak_raw
uint8 checksum_raw
uint8 stage             # 0=OK, 1=VENDOR, 2=START, 3=READ, 4=STOP
int32 error
uint32 good_count
uint32 error_count
uint8 flags             # bit 0=timed read, bit 1=checksum status, bit 2=retry wait, bit 3=vendor valid
uint8 vendor
bool vendor_valid
bool timed_read
bool retry_wait
bool checksum_verified
bool checksum_status_reported
