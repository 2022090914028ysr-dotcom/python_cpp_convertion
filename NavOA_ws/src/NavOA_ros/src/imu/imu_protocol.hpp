#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace imu {

constexpr double kFreshnessSec = 0.1;
constexpr int kAccelFullScaleG = 16;
constexpr double kGravity = 9.8;
constexpr double kGyroFullScaleDeg = 2000.0;
constexpr double kAngleFullScaleDeg = 180.0;
constexpr std::size_t kFrameBytes = 11;
constexpr std::size_t kBlockBytes = 33;
constexpr std::size_t kMaxRxBytes = 2048;

struct Sample {
    double accel_x = 0;
    double accel_y = 0;
    double accel_z = 0;
    double gyro_x = 0;
    double gyro_y = 0;
    double gyro_z = 0;
    double roll = 0;
    double pitch = 0;
    double yaw = 0;
    double sample_time_sec = 0;
    bool valid = false;
};

struct Quaternion {
    double x = 0;
    double y = 0;
    double z = 0;
    double w = 1;
};

// True while the sample is still inside the Python 0.1 s window.
// Age is compared with system time, not with the ROS header stamp.
bool is_fresh(const Sample& sample, double now_sec);

// ZYX quaternion used by scripts/imu_publisher.py.
Quaternion euler_to_quaternion(double roll, double pitch, double yaw);

// Append bytes, drop to the last 2048, then take one 0x51/0x52/0x53 block.
// Bad bytes are discarded one at a time, matching IMUController._extract_imu_frame_block.
bool push_and_extract(std::vector<std::uint8_t>& buffer, const std::uint8_t* data, std::size_t size,
                      std::uint8_t block[kBlockBytes]);

bool parse_block(const std::uint8_t block[kBlockBytes], Sample* sample);

}  // namespace imu
