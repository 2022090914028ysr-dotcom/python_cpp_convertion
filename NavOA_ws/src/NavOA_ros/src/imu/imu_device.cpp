#include "imu_device.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace imu {
namespace {

speed_t baud_constant(int baudrate) {
    switch (baudrate) {
        case 9600: return B9600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        default: return 0;
    }
}

void note_failure(int* count, DeviceResult* result) {
    *count += 1;
    if (*count >= 10) {
        result->repeated_failure = true;
        *count = 0;
    }
}

}  // namespace

bool forbidden_device(const std::string& path) {
    return path.find("ttyS") != std::string::npos || path.find("ttyUSB") != std::string::npos ||
           path.find("ttyAMA") != std::string::npos || path.find("ttyACM") != std::string::npos;
}

ImuDevice::~ImuDevice() { close_port(); }

DeviceResult ImuDevice::open_port(const std::string& path, int baudrate) {
    close_port();
    const speed_t speed = baud_constant(baudrate);
    if (speed == 0) {
        return {DeviceStatus::OpenFailed, "unsupported baud " + std::to_string(baudrate)};
    }
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) {
        return {DeviceStatus::OpenFailed, std::string("open failed: ") + std::strerror(errno)};
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        const int saved = errno;
        ::close(fd);
        return {DeviceStatus::OpenFailed, std::string("tcgetattr failed: ") + std::strerror(saved)};
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= static_cast<unsigned>(~(PARENB | CSTOPB | CSIZE));
    tio.c_cflag |= CS8;
#ifdef CRTSCTS
    tio.c_cflag &= static_cast<unsigned>(~CRTSCTS);
#endif
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        const int saved = errno;
        ::close(fd);
        return {DeviceStatus::OpenFailed, std::string("tcsetattr failed: ") + std::strerror(saved)};
    }
    fd_ = fd;
    path_ = path;
    rx_.clear();
    error_count_ = 0;
    return {DeviceStatus::Ok, "opened " + path};
}

int ImuDevice::bytes_waiting() const {
    int count = 0;
    if (fd_ < 0 || ::ioctl(fd_, FIONREAD, &count) != 0) return 0;
    return count;
}

DeviceResult ImuDevice::write_query() {
    std::lock_guard<std::mutex> lock(write_mu_);
    if (fd_ < 0) return {DeviceStatus::Closed, "serial port is not open"};
    std::size_t offset = 0;
    while (offset < sizeof(kQuery)) {
        const ssize_t wrote = ::write(fd_, kQuery + offset, sizeof(kQuery) - offset);
        if (wrote < 0) {
            if (errno == EINTR) continue;
            return {DeviceStatus::WriteFailed, std::string("query write failed: ") + std::strerror(errno)};
        }
        if (wrote == 0) return {DeviceStatus::WriteFailed, "query short write"};
        offset += static_cast<std::size_t>(wrote);
    }
    return {DeviceStatus::Ok, ""};
}

DeviceResult ImuDevice::read_once(double now_sec) {
    const DeviceResult wrote = write_query();
    if (wrote.status != DeviceStatus::Ok) {
        note_failure(&error_count_, const_cast<DeviceResult*>(&wrote));
        return wrote;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    while (std::chrono::steady_clock::now() < deadline) {
        if (bytes_waiting() >= 22) break;
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        ::poll(&pfd, 1, 1);
    }
    std::uint8_t chunk[512];
    std::vector<std::uint8_t> incoming;
    for (;;) {
        const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            DeviceResult failed{DeviceStatus::ReadFailed, std::string("read failed: ") + std::strerror(errno)};
            note_failure(&error_count_, &failed);
            return failed;
        }
        if (n == 0) break;
        incoming.insert(incoming.end(), chunk, chunk + n);
        if (bytes_waiting() <= 0) break;
    }
    std::uint8_t block[kBlockBytes];
    const bool got = push_and_extract(rx_, incoming.data(), incoming.size(), block);
    if (!got) {
        DeviceResult none{DeviceStatus::NoFrame, ""};
        note_failure(&error_count_, &none);
        if (error_count_ == 0 && none.detail == "ten consecutive IMU reads failed") {
            none.detail = "ten consecutive IMU reads failed";
        }
        return none;
    }
    Sample parsed;
    if (!parse_block(block, &parsed)) {
        DeviceResult none{DeviceStatus::NoFrame, "parse failed"};
        note_failure(&error_count_, &none);
        return none;
    }
    parsed.sample_time_sec = now_sec;
    {
        std::lock_guard<std::mutex> lock(mu_);
        latest_ = parsed;
    }
    error_count_ = 0;
    return {DeviceStatus::Ok, ""};
}

void ImuDevice::close_port() {
    std::lock_guard<std::mutex> lock(write_mu_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool ImuDevice::is_open() const { return fd_ >= 0; }

Sample ImuDevice::latest() const {
    std::lock_guard<std::mutex> lock(mu_);
    return latest_;
}

}  // namespace imu
