#include "imu_device.hpp"

#include <pty.h>
#include <poll.h>
#include <unistd.h>

#include <cmath>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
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

bool process_has_real_serial() {
    for (int fd = 0; fd < 64; ++fd) {
        char link[256];
        const ssize_t n = ::readlink(("/proc/self/fd/" + std::to_string(fd)).c_str(), link, sizeof(link) - 1);
        if (n < 0) continue;
        link[n] = '\0';
        if (imu::forbidden_device(link)) return true;
    }
    return false;
}

std::vector<std::uint8_t> read_n(int fd, std::size_t count) {
    std::vector<std::uint8_t> out;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (out.size() < count && std::chrono::steady_clock::now() < deadline) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        if (::poll(&pfd, 1, 20) <= 0) continue;
        std::uint8_t buf[64];
        const ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n > 0) out.insert(out.end(), buf, buf + n);
    }
    return out;
}

}  // namespace

int main() {
    expect(imu::forbidden_device("/dev/ttys*"), "forbid_ttys*");
    expect(imu::forbidden_device("/dev/ttyS7"), "forbid_ttyS7");
    expect(!process_has_real_serial(), "no_real_serial_before");

    int master = -1;
    int slave = -1;
    char name[128] = {};
    expect(::openpty(&master, &slave, name, nullptr, nullptr) == 0, "open_pty");
    const std::string path = name;
    expect(path.find("/dev/pts/") == 0, "pty_path " + path);
    ::close(slave);

    imu::ImuDevice device;
    const auto opened = device.open_port(path, 230400);
    expect(opened.status == imu::DeviceStatus::Ok, "open_slave " + opened.detail);
    expect(!process_has_real_serial(), "no_real_serial_after_open");

    const std::uint8_t block[] = {
        0x55, 0x51, 0xE8, 0x03, 0x30, 0xF8, 0x00, 0x40, 0x00, 0x00, 0xF9,
        0x55, 0x52, 0x64, 0x00, 0x9C, 0xFF, 0x32, 0x00, 0x00, 0x00, 0xD8,
        0x55, 0x53, 0x1C, 0x07, 0x72, 0xFC, 0x38, 0x0E, 0x00, 0x00, 0x7F};
    imu::DeviceResult result{imu::DeviceStatus::Closed, ""};
    std::thread responder([&] {
        const auto query = read_n(master, 5);
        expect(query.size() == 5 && query[0] == 0xFF && query[1] == 0xAA && query[2] == 0x03 &&
                   query[3] == 0x0C && query[4] == 0x00,
               "query_bytes");
        ::write(master, block, sizeof(block));
    });
    result = device.read_once(1000.0);
    responder.join();
    expect(result.status == imu::DeviceStatus::Ok, "read_ok " + result.detail);
    const imu::Sample sample = device.latest();
    expect(sample.valid && std::abs(sample.accel_z - 78.4) < 1e-12, "pty_accel_z");
    expect(sample.sample_time_sec == 1000.0, "sample_time_from_caller");

    const auto idle = device.read_once(1000.05);
    expect(idle.status == imu::DeviceStatus::NoFrame, "idle_without_bytes");
    expect(device.latest().accel_z == sample.accel_z, "idle_keeps_last_sample");

    device.close_port();
    expect(!device.is_open(), "closed");
    expect(!process_has_real_serial(), "no_real_serial_after_close");

    const auto missing = device.open_port("/tmp/imu_publisher_missing_port", 230400);
    expect(missing.status == imu::DeviceStatus::OpenFailed, "open_missing " + missing.detail);
    expect(!device.is_open(), "missing_stays_closed");
    expect(!process_has_real_serial(), "missing_no_real_serial");

    ::close(master);
    if (failures != 0) {
        std::cerr << "IMU_PTY_FAIL " << failures << "\n";
        return 1;
    }
    std::cout << "IMU_PTY_PASS\n";
    return 0;
}
