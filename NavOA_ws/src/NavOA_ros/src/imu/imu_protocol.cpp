#include "imu_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.141592653589793;
}

namespace imu {
namespace {

int signed16(int raw) {
    if (raw >= 32768) raw -= 65536;
    return raw;
}

int read_le_i16(const std::uint8_t* data) {
    return signed16((static_cast<int>(data[1]) << 8) | data[0]);
}

bool valid_frame(const std::uint8_t* frame, std::uint8_t type) {
    if (frame[0] != 0x55 || frame[1] != type) return false;
    int sum = 0;
    for (int i = 0; i < 10; ++i) sum += frame[i];
    return (sum & 0xFF) == frame[10];
}

bool extract_one(std::vector<std::uint8_t>& buffer, std::uint8_t block[kBlockBytes]) {
    while (buffer.size() >= kBlockBytes) {
        std::size_t head = 0;
        while (head < buffer.size() && buffer[head] != 0x55) ++head;
        if (head == buffer.size()) {
            buffer.clear();
            return false;
        }
        if (head > 0) {
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(head));
            if (buffer.size() < kBlockBytes) return false;
        }
        if (valid_frame(buffer.data(), 0x51) && valid_frame(buffer.data() + 11, 0x52) &&
            valid_frame(buffer.data() + 22, 0x53)) {
            std::copy(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(kBlockBytes), block);
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(kBlockBytes));
            return true;
        }
        buffer.erase(buffer.begin());
    }
    return false;
}

}  // namespace

bool is_fresh(const Sample& sample, double now_sec) {
    if (!sample.valid) return false;
    return !((now_sec - sample.sample_time_sec) > kFreshnessSec);
}

Quaternion euler_to_quaternion(double roll, double pitch, double yaw) {
    const double qx = std::sin(roll / 2) * std::cos(pitch / 2) * std::cos(yaw / 2) -
                      std::cos(roll / 2) * std::sin(pitch / 2) * std::sin(yaw / 2);
    const double qy = std::cos(roll / 2) * std::sin(pitch / 2) * std::cos(yaw / 2) +
                      std::sin(roll / 2) * std::cos(pitch / 2) * std::sin(yaw / 2);
    const double qz = std::cos(roll / 2) * std::cos(pitch / 2) * std::sin(yaw / 2) -
                      std::sin(roll / 2) * std::sin(pitch / 2) * std::cos(yaw / 2);
    const double qw = std::cos(roll / 2) * std::cos(pitch / 2) * std::cos(yaw / 2) +
                      std::sin(roll / 2) * std::sin(pitch / 2) * std::sin(yaw / 2);
    return {qx, qy, qz, qw};
}

bool push_and_extract(std::vector<std::uint8_t>& buffer, const std::uint8_t* data, std::size_t size,
                      std::uint8_t block[kBlockBytes]) {
    if (data != nullptr && size > 0) {
        buffer.insert(buffer.end(), data, data + size);
    }
    if (buffer.size() > kMaxRxBytes) {
        buffer.erase(buffer.begin(), buffer.end() - static_cast<std::ptrdiff_t>(kMaxRxBytes));
    }
    return extract_one(buffer, block);
}

bool parse_block(const std::uint8_t block[kBlockBytes], Sample* sample) {
    if (sample == nullptr) return false;
    const int ax = read_le_i16(block + 2);
    const int ay = read_le_i16(block + 4);
    const int az = read_le_i16(block + 6);
    const int wx = read_le_i16(block + 13);
    const int wy = read_le_i16(block + 15);
    const int wz = read_le_i16(block + 17);
    const int rx = read_le_i16(block + 24);
    const int ry = read_le_i16(block + 26);
    const int rz = read_le_i16(block + 28);
    sample->accel_x = ax / 32768.0 * kAccelFullScaleG * kGravity;
    sample->accel_y = ay / 32768.0 * kAccelFullScaleG * kGravity;
    sample->accel_z = az / 32768.0 * kAccelFullScaleG * kGravity;
    sample->gyro_x = (wx / 32768.0 * kGyroFullScaleDeg) * (kPi / 180.0);
    sample->gyro_y = (wy / 32768.0 * kGyroFullScaleDeg) * (kPi / 180.0);
    sample->gyro_z = (wz / 32768.0 * kGyroFullScaleDeg) * (kPi / 180.0);
    sample->roll = (rx / 32768.0 * kAngleFullScaleDeg) * (kPi / 180.0);
    sample->pitch = (ry / 32768.0 * kAngleFullScaleDeg) * (kPi / 180.0);
    sample->yaw = (rz / 32768.0 * kAngleFullScaleDeg) * (kPi / 180.0);
    sample->valid = true;
    return true;
}

}  // namespace imu
