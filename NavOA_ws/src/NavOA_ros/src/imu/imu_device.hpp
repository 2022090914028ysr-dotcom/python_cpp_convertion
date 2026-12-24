#pragma once

#include "imu_protocol.hpp"

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace imu {

enum class DeviceStatus {
    Ok,
    NoFrame,
    OpenFailed,
    WriteFailed,
    ReadFailed,
    Closed,
};

struct DeviceResult {
    DeviceStatus status = DeviceStatus::Closed;
    std::string detail;
    bool repeated_failure = false;
};

// WIT serial reader. A failed open leaves the device closed and never
// synthesizes samples. Explicit simulation is a separate, opt-in mode.
class ImuDevice {
public:
    static constexpr std::uint8_t kQuery[5] = {0xFF, 0xAA, 0x03, 0x0C, 0x00};

    ImuDevice() = default;
    ~ImuDevice();
    ImuDevice(const ImuDevice&) = delete;
    ImuDevice& operator=(const ImuDevice&) = delete;

    DeviceResult open_port(const std::string& path, int baudrate);
    // One Python read cycle: query, wait up to 50 ms, parse one block.
    // Does not synthesize a sample when the port or the frame is bad.
    DeviceResult read_once(double now_sec);
    void close_port();
    bool is_open() const;
    Sample latest() const;
    const std::string& path() const { return path_; }

private:
    void reader_loop();
    DeviceResult write_query();
    int bytes_waiting() const;

    int fd_ = -1;
    std::string path_;
    std::vector<std::uint8_t> rx_;
    Sample latest_;
    mutable std::mutex mu_;
    std::mutex write_mu_;
    int error_count_ = 0;
};

bool forbidden_device(const std::string& path);

}  // namespace imu
