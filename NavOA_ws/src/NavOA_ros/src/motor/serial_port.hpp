#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace motor {

enum class IoStatus {
    Ok,
    OpenFailed,
    ShortWrite,
    WriteFailed,
    NotOpen,
};

struct IoResult {
    IoStatus status = IoStatus::NotOpen;
    std::string detail;
};

// wrote == 0, or a positive partial write followed by an error, is a short write.
// A negative result before any byte is a write failure.
IoStatus classify_write_result(long wrote, bool any_bytes_already);

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort();
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    IoResult open_port(const std::string& path);
    IoResult write_all(const uint8_t* data, std::size_t size);
    // Write, then read until timeout_ms. The serial mutex is held for the whole
    // exchange, so a speed frame cannot split this request from its reply.
    // timeout_ms is the longest a later stop write waits for this transaction.
    IoResult exchange(const uint8_t* tx, std::size_t tx_size, uint8_t* rx, std::size_t rx_capacity,
                      int timeout_ms, std::size_t* received, int* elapsed_ms = nullptr);
    void close_port();
    bool is_open() const;
    const std::string& path() const { return path_; }

private:
    IoResult write_unlocked(const uint8_t* data, std::size_t size);
    int fd_ = -1;
    std::string path_;
    mutable std::mutex write_mu_;
};

}  // namespace motor
