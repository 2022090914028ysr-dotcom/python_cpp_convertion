#include "serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>

namespace motor {

IoStatus classify_write_result(long wrote, bool any_bytes_already) {
    if (wrote > 0) return IoStatus::Ok;
    if (wrote == 0 || any_bytes_already) return IoStatus::ShortWrite;
    return IoStatus::WriteFailed;
}

SerialPort::~SerialPort() { close_port(); }

IoResult SerialPort::open_port(const std::string& path) {
    close_port();
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) {
        return {IoStatus::OpenFailed, std::string("open failed: ") + std::strerror(errno)};
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        const int saved = errno;
        ::close(fd);
        return {IoStatus::OpenFailed, std::string("tcgetattr failed: ") + std::strerror(saved)};
    }
    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= static_cast<unsigned>(~(PARENB | CSTOPB | CSIZE));
    tio.c_cflag |= CS8;
#ifdef CRTSCTS
    tio.c_cflag &= static_cast<unsigned>(~CRTSCTS);
#endif
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        const int saved = errno;
        ::close(fd);
        return {IoStatus::OpenFailed, std::string("tcsetattr failed: ") + std::strerror(saved)};
    }
    fd_ = fd;
    path_ = path;
    return {IoStatus::Ok, "opened " + path};
}

IoResult SerialPort::write_unlocked(const uint8_t* data, std::size_t size) {
    if (fd_ < 0) return {IoStatus::NotOpen, "serial port is not open"};
    std::size_t offset = 0;
    while (offset < size) {
        const ssize_t wrote = ::write(fd_, data + offset, size - offset);
        if (wrote < 0 && errno == EINTR) continue;
        const IoStatus classified = classify_write_result(static_cast<long>(wrote), offset > 0);
        if (classified != IoStatus::Ok) {
            const char* why = classified == IoStatus::ShortWrite ? "short write" : "write failed";
            return {classified, std::string(why) + ": " + std::strerror(errno)};
        }
        offset += static_cast<std::size_t>(wrote);
    }
    return {IoStatus::Ok, ""};
}

IoResult SerialPort::write_all(const uint8_t* data, std::size_t size) {
    std::lock_guard<std::mutex> lock(write_mu_);
    return write_unlocked(data, size);
}

IoResult SerialPort::exchange(const uint8_t* tx, std::size_t tx_size, uint8_t* rx, std::size_t rx_capacity,
                              int timeout_ms, std::size_t* received, int* elapsed_ms) {
    std::lock_guard<std::mutex> lock(write_mu_);
    if (received != nullptr) *received = 0;
    if (elapsed_ms != nullptr) *elapsed_ms = 0;
    if (fd_ < 0) return {IoStatus::NotOpen, "serial port is not open"};
    // Drop unread bytes from an older reply so they are not parsed as this one.
    tcflush(fd_, TCIFLUSH);
    const IoResult wrote = write_unlocked(tx, tx_size);
    if (wrote.status != IoStatus::Ok) return wrote;

    std::size_t got = 0;
    const auto read_started = std::chrono::steady_clock::now();
    const auto deadline = read_started + std::chrono::milliseconds(timeout_ms);
    const auto note_elapsed = [&]() {
        if (elapsed_ms == nullptr) return;
        *elapsed_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                            std::chrono::steady_clock::now() - read_started)
                                            .count());
    };
    while (got < rx_capacity && std::chrono::steady_clock::now() < deadline) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                              deadline - std::chrono::steady_clock::now())
                              .count();
        if (left <= 0) break;
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, static_cast<int>(left));
        if (ready < 0) {
            if (errno == EINTR) continue;
            if (received != nullptr) *received = got;
            note_elapsed();
            return {IoStatus::WriteFailed, std::string("poll failed: ") + std::strerror(errno)};
        }
        if (ready == 0) break;
        const ssize_t n = ::read(fd_, rx + got, rx_capacity - got);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (received != nullptr) *received = got;
            note_elapsed();
            return {IoStatus::WriteFailed, std::string("read failed: ") + std::strerror(errno)};
        }
        if (n == 0) break;
        got += static_cast<std::size_t>(n);
    }
    if (received != nullptr) *received = got;
    note_elapsed();
    if (got == 0) return {IoStatus::Ok, "read timeout"};
    return {IoStatus::Ok, ""};
}

void SerialPort::close_port() {
    std::lock_guard<std::mutex> lock(write_mu_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::is_open() const { return fd_ >= 0; }

}  // namespace motor
