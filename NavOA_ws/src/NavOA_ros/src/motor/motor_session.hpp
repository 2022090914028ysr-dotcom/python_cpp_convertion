#pragma once

#include "motor_protocol.hpp"
#include "serial_port.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace motor {

enum class SessionStatus {
    Ok,
    OpenFailed,
    InitFailed,
    WriteFailed,
    ShortWrite,
    NotOpen,
    RejectedNonFinite,
    RpmOverflow,
};

struct SessionResult {
    SessionStatus status = SessionStatus::NotOpen;
    std::string detail;
};

class MotorSession {
public:
    explicit MotorSession(SerialPort& port);
    ~MotorSession();

    SessionResult open(const std::string& path);
    // Velocity mode, sync mode, enable, zero speed. Each step is 5 ms apart.
    // The init zero does not arm the command timeout.
    SessionResult initialize();
    SessionResult send_twist(double linear_x, double angular_z, double now_sec, TimeoutGate* gate);
    SessionResult send_rpm(int left_rpm, int right_rpm);
    SessionResult poll_timeout(double now_sec, TimeoutGate* gate);
    // One 0x20AB transaction. Does not mean the motor is enabled.
    SpeedRegisterReply read_speed_feedback();
    struct SpeedReplySnapshot {
        std::uint64_t sequence = 0;
        SpeedRegisterReply reply;
    };
    SpeedReplySnapshot latest_speed_reply() const;
    // Zero speed, 5 ms, then disable 0x200E=7. Stops the read thread first.
    SessionResult shutdown();
    void start_reader();
    void stop_reader();

private:
    SessionResult write_frame(const std::vector<uint8_t>& frame, const char* what);
    void reader_loop();

    SerialPort& port_;
    std::atomic<bool> reader_run_{false};
    std::thread reader_;
    mutable std::mutex reply_mu_;
    SpeedReplySnapshot latest_;
};

}  // namespace motor
