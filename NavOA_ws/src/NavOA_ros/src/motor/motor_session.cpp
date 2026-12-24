#include "motor_session.hpp"

#include <chrono>
#include <thread>

namespace motor {
namespace {

void pause_5ms() {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

SessionStatus from_io(IoStatus status) {
    if (status == IoStatus::Ok) return SessionStatus::Ok;
    if (status == IoStatus::OpenFailed) return SessionStatus::OpenFailed;
    if (status == IoStatus::ShortWrite) return SessionStatus::ShortWrite;
    if (status == IoStatus::WriteFailed) return SessionStatus::WriteFailed;
    return SessionStatus::NotOpen;
}

}  // namespace

MotorSession::MotorSession(SerialPort& port) : port_(port) {}

MotorSession::~MotorSession() { stop_reader(); }

SessionResult MotorSession::open(const std::string& path) {
    const IoResult opened = port_.open_port(path);
    return {from_io(opened.status), opened.detail};
}

SessionResult MotorSession::write_frame(const std::vector<uint8_t>& frame, const char* what) {
    const IoResult wrote = port_.write_all(frame.data(), frame.size());
    if (wrote.status != IoStatus::Ok) {
        return {from_io(wrote.status), std::string(what) + ": " + wrote.detail};
    }
    return {SessionStatus::Ok, what};
}

SessionResult MotorSession::initialize() {
    if (!port_.is_open()) return {SessionStatus::NotOpen, "initialize without an open port"};
    const std::vector<std::pair<std::vector<uint8_t>, const char*>> steps = {
        {velocity_mode_frame(), "velocity mode"},
        {sync_mode_frame(), "sync mode"},
        {enable_frame(), "enable"},
        {zero_velocity_frame(), "init zero"},
    };
    bool enabled = false;
    for (std::size_t index = 0; index < steps.size(); ++index) {
        const SessionResult wrote = write_frame(steps[index].first, steps[index].second);
        if (wrote.status != SessionStatus::Ok) {
            if (enabled) {
                write_frame(disable_frame(), "disable after failed init");
            }
            return {SessionStatus::InitFailed, wrote.detail};
        }
        if (std::string(steps[index].second) == "enable") enabled = true;
        pause_5ms();
    }
    return {SessionStatus::Ok, "initialized"};
}

SessionResult MotorSession::send_rpm(int left_rpm, int right_rpm) {
    if (left_rpm < -32768 || left_rpm > 32767 || right_rpm < -32768 || right_rpm > 32767) {
        return {SessionStatus::RpmOverflow, "rpm does not fit int16"};
    }
    return write_frame(sync_velocity_frame(left_rpm, right_rpm), "velocity");
}

SessionResult MotorSession::send_twist(double linear_x, double angular_z, double now_sec, TimeoutGate* gate) {
    const Command command = command_from_twist(linear_x, angular_z);
    if (command.status == CommandStatus::RejectedNonFinite) {
        return {SessionStatus::RejectedNonFinite, "rejected non-finite twist"};
    }
    if (command.status == CommandStatus::RpmOverflow) {
        return {SessionStatus::RpmOverflow, "rpm overflow"};
    }
    const SessionResult wrote = send_rpm(command.rpm.left, command.rpm.right);
    if (wrote.status == SessionStatus::Ok && gate != nullptr) {
        gate->note_sent(now_sec);
    }
    return wrote;
}

SpeedRegisterReply MotorSession::read_speed_feedback() {
    const std::vector<uint8_t> request = read_speed_frame();
    // 64 bytes covers an 8-byte TX echo plus a 9-byte reply without truncating the raw log.
    // Parsing still uses the bytes as received; echo handling is not decided here.
    uint8_t reply[64] = {};
    std::size_t got = 0;
    int elapsed_ms = 0;
    const IoResult io = port_.exchange(request.data(), request.size(), reply, sizeof(reply), 50, &got, &elapsed_ms);
    if (io.status != IoStatus::Ok) {
        SpeedRegisterReply failed;
        failed.kind = SpeedReplyKind::IoFailure;
        failed.detail = io.detail;
        failed.elapsed_ms = elapsed_ms;
        if (got > 0) failed.raw.assign(reply, reply + got);
        return failed;
    }
    SpeedRegisterReply parsed = parse_speed_reply(reply, got);
    parsed.elapsed_ms = elapsed_ms;
    if (io.detail == "read timeout" && got == 0) {
        parsed.kind = SpeedReplyKind::Timeout;
        parsed.detail = io.detail;
        parsed.left_register_rpm = 0.0;
        parsed.right_register_rpm = 0.0;
    }
    return parsed;
}

MotorSession::SpeedReplySnapshot MotorSession::latest_speed_reply() const {
    std::lock_guard<std::mutex> lock(reply_mu_);
    return latest_;
}

SessionResult MotorSession::poll_timeout(double now_sec, TimeoutGate* gate) {
    if (gate == nullptr || !gate->zero_due(now_sec)) {
        return {SessionStatus::Ok, "timeout idle"};
    }
    const SessionResult wrote = send_rpm(0, 0);
    if (wrote.status == SessionStatus::Ok) {
        gate->note_sent(now_sec);
        return {SessionStatus::Ok, "timeout zero"};
    }
    return wrote;
}

SessionResult MotorSession::shutdown() {
    stop_reader();
    const SessionResult zero = write_frame(zero_velocity_frame(), "shutdown zero");
    pause_5ms();
    const SessionResult disabled = write_frame(disable_frame(), "disable");
    port_.close_port();
    if (zero.status != SessionStatus::Ok) return zero;
    return disabled;
}

void MotorSession::start_reader() {
    if (reader_run_.exchange(true)) return;
    reader_ = std::thread([this] { reader_loop(); });
}

void MotorSession::stop_reader() {
    reader_run_ = false;
    if (reader_.joinable()) reader_.join();
}

void MotorSession::reader_loop() {
    while (reader_run_) {
        const SpeedRegisterReply reply = read_speed_feedback();
        {
            std::lock_guard<std::mutex> lock(reply_mu_);
            latest_.reply = reply;
            ++latest_.sequence;
        }
        for (int i = 0; i < 10 && reader_run_; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

}  // namespace motor
