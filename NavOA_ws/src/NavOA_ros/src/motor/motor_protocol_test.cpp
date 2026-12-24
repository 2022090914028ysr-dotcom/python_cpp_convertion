#include "motor_protocol.hpp"

#include "serial_port.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>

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

void expect_hex(const std::vector<uint8_t>& frame, const std::string& hex, const std::string& name) {
    const std::string got = motor::to_hex(frame);
    expect(got == hex, name + " got " + got);
}

}  // namespace

int main() {
    using namespace motor;
    expect_hex(velocity_mode_frame(), "0106200d000353c8", "velocity_mode");
    expect_hex(sync_mode_frame(), "0106200f000173c9", "sync_mode");
    expect_hex(enable_frame(), "0106200e0008e20f", "enable");
    expect_hex(zero_velocity_frame(), "011020880002040000000063a8", "zero_velocity");
    expect_hex(disable_frame(), "0106200e0007a20b", "disable");
    expect_hex(sync_velocity_frame(100, -50), "0110208800020400640032a3a2", "left_100_right_neg50");

    const Command sample = command_from_twist(0.25, 0.5);
    expect(sample.status == CommandStatus::Ok, "sample_ok");
    expect(sample.rpm.left == 47 && sample.rpm.right == 22, "sample_rpm_47_22");
    expect_hex(sync_velocity_frame(sample.rpm.left, sample.rpm.right),
               "01102088000204002fffea921e", "sample_frame");

    const Command reverse = command_from_twist(-0.25, -0.5);
    expect(reverse.status == CommandStatus::Ok, "reverse_ok");
    expect(reverse.rpm.left == -47 && reverse.rpm.right == -22, "reverse_rpm");
    expect_hex(sync_velocity_frame(-47, -22), "01102088000204ffd10016824b", "reverse_frame");

    const Command stopped = command_from_twist(0.0, 0.0);
    expect(stopped.status == CommandStatus::Ok && stopped.rpm.left == 0 && stopped.rpm.right == 0, "zero_twist");

    const Command fast = command_from_twist(3.0, 2.0);
    const Command limit = command_from_twist(kMaxLinear, kMaxAngular);
    expect(fast.status == CommandStatus::Ok && fast.rpm.left == limit.rpm.left &&
               fast.rpm.right == limit.rpm.right,
           "finite_clamp_matches_limits");
    const Command backward = command_from_twist(-9.0, -4.0);
    const Command low = command_from_twist(-kMaxLinear, -kMaxAngular);
    expect(backward.rpm.left == low.rpm.left && backward.rpm.right == low.rpm.right, "negative_clamp");

    expect(python_round_to_int(0.5) == 0, "tie_0_5");
    expect(python_round_to_int(1.5) == 2, "tie_1_5");
    expect(python_round_to_int(2.5) == 2, "tie_2_5");
    expect(python_round_to_int(3.5) == 4, "tie_3_5");
    expect(python_round_to_int(-0.5) == 0, "tie_neg_0_5");
    expect(python_round_to_int(-1.5) == -2, "tie_neg_1_5");
    expect(python_round_to_int(-2.5) == -2, "tie_neg_2_5");
    expect(python_round_to_int(2.4) == 2 && python_round_to_int(2.6) == 3, "nontie_round");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const Command nan_cmd = command_from_twist(nan, 0.0);
    const Command inf_cmd = command_from_twist(inf, 0.0);
    const Command ninf_cmd = command_from_twist(0.0, -inf);
    expect(nan_cmd.status == CommandStatus::RejectedNonFinite && nan_cmd.rpm.left == 0, "reject_nan");
    expect(inf_cmd.status == CommandStatus::RejectedNonFinite, "reject_pos_inf");
    expect(ninf_cmd.status == CommandStatus::RejectedNonFinite, "reject_neg_inf");

    double left_fb = 0.0;
    double right_fb = 0.0;
    const uint8_t feedback[4] = {0x00, 0x0A, 0xFF, 0xF6};
    expect(decode_speed_feedback(feedback, &left_fb, &right_fb), "feedback_decode");
    expect(left_fb == 1.0 && right_fb == -1.0, "feedback_tenth_rpm");

    uint8_t good[9] = {0x01, 0x03, 0x04, 0x00, 0x0A, 0xFF, 0xF6, 0x00, 0x00};
    uint16_t good_crc = 0xFFFF;
    for (int i = 0; i < 7; ++i) {
        good_crc = static_cast<uint16_t>(good_crc ^ good[i]);
        for (int bit = 0; bit < 8; ++bit) {
            good_crc = (good_crc & 1) ? static_cast<uint16_t>((good_crc >> 1) ^ 0xA001)
                                       : static_cast<uint16_t>(good_crc >> 1);
        }
    }
    good[7] = static_cast<uint8_t>(good_crc & 0xFF);
    good[8] = static_cast<uint8_t>((good_crc >> 8) & 0xFF);
    const SpeedRegisterReply ok_reply = parse_speed_reply(good, 9);
    expect(ok_reply.kind == SpeedReplyKind::RegisterRpm, "reply_kind_rpm");
    expect(ok_reply.left_register_rpm == 1.0 && ok_reply.right_register_rpm == -1.0, "reply_rpm_values");

    uint8_t bad_crc[9];
    std::memcpy(bad_crc, good, 9);
    bad_crc[8] = static_cast<uint8_t>(bad_crc[8] ^ 0xFF);
    expect(parse_speed_reply(bad_crc, 9).kind == SpeedReplyKind::BadCrc, "reply_bad_crc");
    expect(parse_speed_reply(good, 4).kind == SpeedReplyKind::ShortFrame, "reply_short");
    expect(parse_speed_reply(nullptr, 0).kind == SpeedReplyKind::Timeout, "reply_empty_timeout");

    uint8_t exception[5] = {0x01, 0x83, 0x02, 0x00, 0x00};
    uint16_t ex_crc = 0xFFFF;
    for (int i = 0; i < 3; ++i) {
        ex_crc = static_cast<uint16_t>(ex_crc ^ exception[i]);
        for (int bit = 0; bit < 8; ++bit) {
            ex_crc = (ex_crc & 1) ? static_cast<uint16_t>((ex_crc >> 1) ^ 0xA001)
                                   : static_cast<uint16_t>(ex_crc >> 1);
        }
    }
    exception[3] = static_cast<uint8_t>(ex_crc & 0xFF);
    exception[4] = static_cast<uint8_t>((ex_crc >> 8) & 0xFF);
    const SpeedRegisterReply ex = parse_speed_reply(exception, 5);
    expect(ex.kind == SpeedReplyKind::Exception && ex.exception_code == 0x02, "reply_exception");

    SpeedRegisterReply timeout_log = parse_speed_reply(nullptr, 0);
    timeout_log.elapsed_ms = 50;
    const std::string timeout_text = format_speed_rx_log(timeout_log);
    expect(timeout_text.find("RX_TIMEOUT bytes=0 elapsed_ms=50") != std::string::npos, "log_timeout");
    expect(timeout_text.find("rpm") == std::string::npos, "timeout_is_not_zero_rpm");

    SpeedRegisterReply short_log = parse_speed_reply(good, 5);
    short_log.elapsed_ms = 12;
    const std::string short_text = format_speed_rx_log(short_log);
    expect(short_log.kind == SpeedReplyKind::ShortFrame, "five_bytes_short");
    expect(short_text.find("RX_SHORT bytes=5 raw=") != std::string::npos, "log_short");

    uint8_t wrong_device[9];
    std::memcpy(wrong_device, good, 9);
    wrong_device[0] = 0x02;
    uint16_t wrong_crc = 0xFFFF;
    for (int i = 0; i < 7; ++i) {
        wrong_crc = static_cast<uint16_t>(wrong_crc ^ wrong_device[i]);
        for (int bit = 0; bit < 8; ++bit) {
            wrong_crc = (wrong_crc & 1) ? static_cast<uint16_t>((wrong_crc >> 1) ^ 0xA001)
                                         : static_cast<uint16_t>(wrong_crc >> 1);
        }
    }
    wrong_device[7] = static_cast<uint8_t>(wrong_crc & 0xFF);
    wrong_device[8] = static_cast<uint8_t>((wrong_crc >> 8) & 0xFF);
    SpeedRegisterReply unexpected = parse_speed_reply(wrong_device, 9);
    unexpected.elapsed_ms = 8;
    const std::string unexpected_text = format_speed_rx_log(unexpected);
    expect(unexpected.kind == SpeedReplyKind::ShortFrame, "wrong_device_kind");
    expect(unexpected_text.find("RX_UNEXPECTED bytes=9 raw=02") != std::string::npos, "log_unexpected");

    SpeedRegisterReply crc_log = parse_speed_reply(bad_crc, 9);
    crc_log.elapsed_ms = 9;
    expect(format_speed_rx_log(crc_log).find("RX_CRC_ERROR bytes=9 raw=") != std::string::npos, "log_crc");

    SpeedRegisterReply ex_log = ex;
    ex_log.elapsed_ms = 7;
    const std::string ex_text = format_speed_rx_log(ex_log);
    expect(ex_text.find("RX_MODBUS_EXCEPTION code=0x02") != std::string::npos, "log_exception");
    expect(ex_text.find("left_rpm") == std::string::npos, "exception_is_not_speed");

    SpeedRegisterReply ok_log = ok_reply;
    ok_log.elapsed_ms = 6;
    const std::string ok_text = format_speed_rx_log(ok_log);
    expect(ok_text.find("RX_OK left_rpm=1 right_rpm=-1") != std::string::npos, "log_ok");

    TimeoutGate gate;
    gate.reset(10.0);
    expect(!gate.zero_due(100.0), "unarmed_does_not_timeout");
    gate.note_sent(10.0);
    expect(!gate.zero_due(10.5), "exact_half_second_holds");
    const double just_after = std::nextafter(10.5, 11.0);
    expect(gate.zero_due(just_after), "above_half_second_due");
    gate.note_sent(just_after);
    expect(!gate.zero_due(just_after + 0.5), "zero_send_refreshes");
    const double second = std::nextafter(just_after + 0.5, 100.0);
    expect(gate.zero_due(second), "repeated_zero_due");
    gate.note_sent(second);
    expect(!gate.zero_due(second + 0.5), "third_window_holds");

    TimeoutGate blocked;
    blocked.reset(0.0);
    blocked.note_sent(0.0);
    const Command ignored = command_from_twist(nan, inf);
    expect(ignored.status == CommandStatus::RejectedNonFinite, "nan_stream_rejected");
    expect(blocked.zero_due(std::nextafter(0.5, 1.0)), "nan_stream_does_not_block_timeout");

    expect(classify_write_result(8, false) == IoStatus::Ok, "full_write");
    expect(classify_write_result(0, false) == IoStatus::ShortWrite, "zero_write");
    expect(classify_write_result(-1, false) == IoStatus::WriteFailed, "failed_write");
    expect(classify_write_result(-1, true) == IoStatus::ShortWrite, "partial_then_error");

    if (failures != 0) {
        std::cerr << "PROTOCOL_FAIL " << failures << "\n";
        return 1;
    }
    std::cout << "PROTOCOL_PASS\n";
    return 0;
}
