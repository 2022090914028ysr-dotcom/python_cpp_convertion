#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace motor {

constexpr double kWheelBase = 0.364;
constexpr double kWheelRadius = 0.0695;
constexpr double kPi = 3.14159265359;
constexpr double kMaxLinear = 2.0;
constexpr double kMaxAngular = 1.0;
constexpr double kCommandTimeoutSec = 0.5;
constexpr uint8_t kDeviceId = 0x01;

struct WheelRpm {
    int left = 0;
    int right = 0;
};

enum class CommandStatus {
    Ok,
    RejectedNonFinite,
    RpmOverflow,
};

struct Command {
    CommandStatus status = CommandStatus::RejectedNonFinite;
    WheelRpm rpm;
};

// Python 3 round() ties-to-even. Not std::round.
int python_round_to_int(double value);

// Finite values are clamped to ±2 m/s and ±1 rad/s, then converted to RPM.
// Non-finite input is rejected and must not be clamped into a motion command.
Command command_from_twist(double linear_x, double angular_z);

void append_modbus_crc(std::vector<uint8_t>& frame);
std::vector<uint8_t> write_single_frame(uint16_t address, uint16_t value);
std::vector<uint8_t> sync_velocity_frame(int left_rpm, int right_rpm);
std::vector<uint8_t> read_speed_frame();
std::vector<uint8_t> velocity_mode_frame();
std::vector<uint8_t> sync_mode_frame();
std::vector<uint8_t> enable_frame();
std::vector<uint8_t> disable_frame();
std::vector<uint8_t> zero_velocity_frame();

// Read registers are 0.1 rpm. Write commands stay integer rpm.
// A decoded value is the register reading, not proof the drive is enabled.
bool decode_speed_feedback(const uint8_t data[4], double* left_rpm, double* right_rpm);

// Reply to read_speed_frame(): device 0x01, function 0x03, byte count 4.
// Python waits up to 50 ms and checks length, function code, and CRC.
enum class SpeedReplyKind {
    RegisterRpm,
    Timeout,
    ShortFrame,
    BadCrc,
    Exception,
    IoFailure,
};

struct SpeedRegisterReply {
    SpeedReplyKind kind = SpeedReplyKind::Timeout;
    double left_register_rpm = 0.0;
    double right_register_rpm = 0.0;
    uint8_t exception_code = 0;
    std::string detail;
    // Bytes actually returned for this transaction. Empty means none.
    // A failed read must not be treated as zero rpm.
    std::vector<uint8_t> raw;
    int elapsed_ms = 0;
};

SpeedRegisterReply parse_speed_reply(const uint8_t* data, std::size_t size);

// One line that names the failure. Does not claim the drive is enabled.
std::string format_speed_rx_log(const SpeedRegisterReply& reply);

std::string to_hex(const std::vector<uint8_t>& bytes);

// Armed only after a finite command is successfully sent.
// A due poll repeats a zero command; sending that zero refreshes the deadline.
// Rejected non-finite input must not call note_sent().
class TimeoutGate {
public:
    void reset(double now_sec);
    void note_sent(double now_sec);
    bool zero_due(double now_sec) const;

private:
    double last_sent_sec_ = 0.0;
    bool armed_ = false;
};

}  // namespace motor
