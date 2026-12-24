#include "motor_protocol.hpp"

#include <cmath>
#include <sstream>
#include <iomanip>

namespace motor {
namespace {

void append_u16_be(std::vector<uint8_t>& frame, uint16_t value) {
    frame.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>(value & 0xFF));
}

bool fits_int16(int value) {
    return value >= -32768 && value <= 32767;
}

}  // namespace

int python_round_to_int(double value) {
    const double truncated = std::trunc(value);
    const double fraction = std::fabs(value - truncated);
    if (fraction < 0.5) {
        return static_cast<int>(truncated);
    }
    if (fraction > 0.5) {
        return static_cast<int>(truncated + (value > 0.0 ? 1.0 : -1.0));
    }
    const auto whole = static_cast<long long>(truncated);
    if ((whole % 2) == 0) {
        return static_cast<int>(whole);
    }
    return static_cast<int>(whole + (value > 0.0 ? 1 : -1));
}

Command command_from_twist(double linear_x, double angular_z) {
    Command command;
    if (!std::isfinite(linear_x) || !std::isfinite(angular_z)) {
        command.status = CommandStatus::RejectedNonFinite;
        return command;
    }
    if (linear_x > kMaxLinear) linear_x = kMaxLinear;
    if (linear_x < -kMaxLinear) linear_x = -kMaxLinear;
    if (angular_z > kMaxAngular) angular_z = kMaxAngular;
    if (angular_z < -kMaxAngular) angular_z = -kMaxAngular;

    const double left_velocity = linear_x + (angular_z * kWheelBase) / 2.0;
    const double right_velocity = linear_x - (angular_z * kWheelBase) / 2.0;
    const double scale = 60.0 / (2.0 * kPi);
    command.rpm.left = python_round_to_int((left_velocity / kWheelRadius) * scale);
    command.rpm.right = python_round_to_int((right_velocity / kWheelRadius) * scale);
    if (!fits_int16(command.rpm.left) || !fits_int16(command.rpm.right) ||
        !fits_int16(-command.rpm.right)) {
        command.status = CommandStatus::RpmOverflow;
        return command;
    }
    command.status = CommandStatus::Ok;
    return command;
}

void append_modbus_crc(std::vector<uint8_t>& frame) {
    uint16_t crc = 0xFFFF;
    for (const uint8_t byte : frame) {
        crc = static_cast<uint16_t>(crc ^ byte);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x0001) != 0) {
                crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
            } else {
                crc = static_cast<uint16_t>(crc >> 1);
            }
        }
    }
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
}

std::vector<uint8_t> write_single_frame(uint16_t address, uint16_t value) {
    std::vector<uint8_t> frame;
    frame.push_back(kDeviceId);
    frame.push_back(0x06);
    append_u16_be(frame, address);
    append_u16_be(frame, value);
    append_modbus_crc(frame);
    return frame;
}

std::vector<uint8_t> sync_velocity_frame(int left_rpm, int right_rpm) {
    std::vector<uint8_t> frame;
    frame.push_back(kDeviceId);
    frame.push_back(0x10);
    append_u16_be(frame, 0x2088);
    append_u16_be(frame, 0x0002);
    frame.push_back(0x04);
    append_u16_be(frame, static_cast<uint16_t>(static_cast<int16_t>(left_rpm)));
    append_u16_be(frame, static_cast<uint16_t>(static_cast<int16_t>(-right_rpm)));
    append_modbus_crc(frame);
    return frame;
}

std::vector<uint8_t> read_speed_frame() {
    std::vector<uint8_t> frame;
    frame.push_back(kDeviceId);
    frame.push_back(0x03);
    append_u16_be(frame, 0x20AB);
    append_u16_be(frame, 0x0002);
    append_modbus_crc(frame);
    return frame;
}

std::vector<uint8_t> velocity_mode_frame() { return write_single_frame(0x200D, 0x0003); }
std::vector<uint8_t> sync_mode_frame() { return write_single_frame(0x200F, 0x0001); }
std::vector<uint8_t> enable_frame() { return write_single_frame(0x200E, 0x0008); }
std::vector<uint8_t> disable_frame() { return write_single_frame(0x200E, 0x0007); }
std::vector<uint8_t> zero_velocity_frame() { return sync_velocity_frame(0, 0); }

namespace {

bool crc_matches(const uint8_t* data, std::size_t size) {
    if (size < 2) return false;
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i + 2 < size; ++i) {
        crc = static_cast<uint16_t>(crc ^ data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x0001) != 0) crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
            else crc = static_cast<uint16_t>(crc >> 1);
        }
    }
    const uint16_t got = static_cast<uint16_t>(data[size - 2] | (static_cast<uint16_t>(data[size - 1]) << 8));
    return crc == got;
}

}  // namespace

bool decode_speed_feedback(const uint8_t data[4], double* left_rpm, double* right_rpm) {
    if (left_rpm == nullptr || right_rpm == nullptr) return false;
    const auto left_raw = static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
    const auto right_raw = static_cast<int16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    *left_rpm = static_cast<double>(left_raw) / 10.0;
    *right_rpm = static_cast<double>(right_raw) / 10.0;
    return true;
}

SpeedRegisterReply parse_speed_reply(const uint8_t* data, std::size_t size) {
    SpeedRegisterReply reply;
    if (data != nullptr && size > 0) {
        reply.raw.assign(data, data + size);
    }
    if (data == nullptr || size == 0) {
        reply.kind = SpeedReplyKind::Timeout;
        reply.detail = "no bytes within 50 ms";
        return reply;
    }
    if (size >= 5 && data[0] == kDeviceId && data[1] == static_cast<uint8_t>(0x03 | 0x80)) {
        if (!crc_matches(data, 5)) {
            reply.kind = SpeedReplyKind::BadCrc;
            reply.detail = "exception crc mismatch";
            return reply;
        }
        reply.kind = SpeedReplyKind::Exception;
        reply.exception_code = data[2];
        reply.detail = "modbus exception";
        return reply;
    }
    if (size < 9 || data[0] != kDeviceId || data[1] != 0x03 || data[2] != 4) {
        reply.kind = SpeedReplyKind::ShortFrame;
        reply.detail = "short or unexpected speed reply";
        return reply;
    }
    if (!crc_matches(data, 9)) {
        reply.kind = SpeedReplyKind::BadCrc;
        reply.detail = "speed reply crc mismatch";
        return reply;
    }
    if (!decode_speed_feedback(data + 3, &reply.left_register_rpm, &reply.right_register_rpm)) {
        reply.kind = SpeedReplyKind::ShortFrame;
        reply.detail = "speed payload rejected";
        return reply;
    }
    reply.kind = SpeedReplyKind::RegisterRpm;
    reply.detail = "0x20AB register rpm";
    return reply;
}

std::string format_speed_rx_log(const SpeedRegisterReply& reply) {
    std::ostringstream out;
    out << "0x20AB ";
    const std::string raw = to_hex(reply.raw);
    switch (reply.kind) {
        case SpeedReplyKind::Timeout:
            out << "RX_TIMEOUT bytes=0 elapsed_ms=" << reply.elapsed_ms;
            break;
        case SpeedReplyKind::ShortFrame:
            if (reply.raw.size() >= 9) {
                out << "RX_UNEXPECTED bytes=" << reply.raw.size() << " raw=" << raw;
            } else {
                out << "RX_SHORT bytes=" << reply.raw.size() << " raw=" << raw;
            }
            out << " elapsed_ms=" << reply.elapsed_ms;
            break;
        case SpeedReplyKind::BadCrc:
            out << "RX_CRC_ERROR bytes=" << reply.raw.size() << " raw=" << raw
                << " elapsed_ms=" << reply.elapsed_ms;
            break;
        case SpeedReplyKind::Exception:
            out << "RX_MODBUS_EXCEPTION code=0x" << std::hex << std::setfill('0') << std::setw(2)
                << static_cast<int>(reply.exception_code) << std::dec
                << " bytes=" << reply.raw.size() << " raw=" << raw
                << " elapsed_ms=" << reply.elapsed_ms;
            break;
        case SpeedReplyKind::RegisterRpm:
            out << "RX_OK left_rpm=" << reply.left_register_rpm
                << " right_rpm=" << reply.right_register_rpm
                << " bytes=" << reply.raw.size() << " elapsed_ms=" << reply.elapsed_ms
                << ". Register scale is 0.1 rpm. Not an enable flag.";
            break;
        case SpeedReplyKind::IoFailure:
            out << "RX_IO bytes=" << reply.raw.size() << " raw=" << raw
                << " elapsed_ms=" << reply.elapsed_ms << " detail=" << reply.detail;
            break;
    }
    return out.str();
}

std::string to_hex(const std::vector<uint8_t>& bytes) {
    std::ostringstream out;
    out << std::hex << std::setfill('0');
    for (const uint8_t byte : bytes) {
        out << std::setw(2) << static_cast<int>(byte);
    }
    return out.str();
}

void TimeoutGate::reset(double now_sec) {
    last_sent_sec_ = now_sec;
    armed_ = false;
}

void TimeoutGate::note_sent(double now_sec) {
    last_sent_sec_ = now_sec;
    armed_ = true;
}

bool TimeoutGate::zero_due(double now_sec) const {
    return armed_ && (now_sec - last_sent_sec_) > kCommandTimeoutSec;
}

}  // namespace motor
