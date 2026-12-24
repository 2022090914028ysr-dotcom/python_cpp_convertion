#include "imu_protocol.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace {

int failures = 0;

void expect(bool condition, const std::string& name) {
    if (!condition) {
        std::cerr << "FAIL " << name << "\n";
        ++failures;
    } else {
        std::cout << "PASS " << name << "\n";
    }
}

void expect_near(double got, double want, const std::string& name) {
    expect(std::fabs(got - want) < 1e-12, name);
}

std::vector<std::uint8_t> from_hex(const std::string& hex) {
    std::vector<std::uint8_t> out;
    for (std::size_t i = 0; i < hex.size(); i += 2) {
        out.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    return out;
}

}  // namespace

int main() {
    const auto good = from_hex(
        "5551e80330f800400000f9555264009cff32000000d855531c0772fc380e00007f");
    std::vector<std::uint8_t> buffer;
    std::uint8_t block[imu::kBlockBytes];
    expect(imu::push_and_extract(buffer, good.data(), good.size(), block), "good_block");
    imu::Sample sample;
    expect(imu::parse_block(block, &sample), "parse");
    expect_near(sample.accel_x, 4.78515625, "accel_x");
    expect_near(sample.accel_y, -9.5703125, "accel_y");
    expect_near(sample.accel_z, 78.4, "accel_z");
    expect_near(sample.gyro_x, 0.10652644360316953, "gyro_x");
    expect_near(sample.gyro_y, -0.10652644360316953, "gyro_y");
    expect_near(sample.gyro_z, 0.05326322180158476, "gyro_z");
    expect_near(sample.roll, 0.1744903146219917, "roll");
    expect_near(sample.pitch, -0.08724515731099584, "pitch");
    expect_near(sample.yaw, 0.3489806292439834, "yaw");
    const imu::Quaternion q = imu::euler_to_quaternion(sample.roll, sample.pitch, sample.yaw);
    expect_near(q.x, 0.09327171464799969, "quat_x");
    expect_near(q.y, -0.027670504526881544, "quat_y");
    expect_near(q.z, 0.176523513903087, "quat_z");
    expect_near(q.w, 0.9794764823440921, "quat_w");

    auto bad = good;
    bad[10] = static_cast<std::uint8_t>(bad[10] ^ 0xFF);
    std::vector<std::uint8_t> bad_buffer;
    expect(!imu::push_and_extract(bad_buffer, bad.data(), bad.size(), block), "bad_checksum");

    const std::uint8_t other[] = {0x55, 0x54, 0, 0, 0, 0, 0, 0, 0, 0, static_cast<std::uint8_t>(0x55 + 0x54)};
    std::vector<std::uint8_t> mixed{0x00, 0x11, 0x22};
    mixed.insert(mixed.end(), other, other + sizeof(other));
    mixed.insert(mixed.end(), good.begin(), good.end());
    std::vector<std::uint8_t> mixed_buffer;
    expect(imu::push_and_extract(mixed_buffer, mixed.data(), mixed.size(), block), "resync");
    imu::Sample resynced;
    expect(imu::parse_block(block, &resynced) && resynced.accel_x == sample.accel_x, "resync_values");

    std::vector<std::uint8_t> partial;
    expect(!imu::push_and_extract(partial, good.data(), 20, block), "truncated");
    expect(imu::push_and_extract(partial, good.data() + 20, good.size() - 20, block), "truncated_completed");

    sample.sample_time_sec = 10.0;
    sample.valid = true;
    const double limit = 10.0 + imu::kFreshnessSec;
    expect(imu::is_fresh(sample, limit), "exact_freshness_holds");
    expect(!imu::is_fresh(sample, std::nextafter(limit, 100.0)), "above_freshness_drops");
    expect(imu::is_fresh(sample, limit) && imu::is_fresh(sample, limit), "republish_same_sample");
    sample.valid = false;
    expect(!imu::is_fresh(sample, 10.0), "invalid_not_published");

    if (failures != 0) {
        std::cerr << "IMU_PROTOCOL_FAIL " << failures << "\n";
        return 1;
    }
    std::cout << "IMU_PROTOCOL_PASS\n";
    return 0;
}
