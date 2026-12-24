#include "motor_session.hpp"

#include <fcntl.h>
#include <pty.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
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

bool forbidden_path(const std::string& path) {
    return path.find("ttyS") != std::string::npos || path.find("ttyUSB") != std::string::npos ||
           path.find("ttyAMA") != std::string::npos || path.find("ttyACM") != std::string::npos;
}

bool process_has_real_serial() {
    const std::string fd_dir = "/proc/self/fd";
    // A direct scan via readlink is enough; this test never opens a motor device.
    for (int fd = 0; fd < 64; ++fd) {
        char link[256];
        const ssize_t n = ::readlink((fd_dir + "/" + std::to_string(fd)).c_str(), link, sizeof(link) - 1);
        if (n < 0) continue;
        link[n] = '\0';
        if (forbidden_path(link)) return true;
    }
    return false;
}

std::vector<uint8_t> read_until(int master, int timeout_ms, std::size_t min_bytes) {
    std::vector<uint8_t> bytes;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (bytes.size() < min_bytes && std::chrono::steady_clock::now() < deadline) {
        pollfd pfd{};
        pfd.fd = master;
        pfd.events = POLLIN;
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                              deadline - std::chrono::steady_clock::now())
                              .count();
        if (left <= 0) break;
        if (::poll(&pfd, 1, static_cast<int>(left)) <= 0) continue;
        uint8_t buffer[256];
        const ssize_t n = ::read(master, buffer, sizeof(buffer));
        if (n > 0) bytes.insert(bytes.end(), buffer, buffer + n);
    }
    return bytes;
}

std::vector<uint8_t> read_available(int master, int quiet_ms) {
    std::vector<uint8_t> bytes;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(quiet_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        pollfd pfd{};
        pfd.fd = master;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 20);
        if (ready <= 0) continue;
        uint8_t buffer[256];
        const ssize_t n = ::read(master, buffer, sizeof(buffer));
        if (n > 0) {
            bytes.insert(bytes.end(), buffer, buffer + n);
        }
    }
    return bytes;
}

uint16_t crc16(const uint8_t* data, std::size_t size) {
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < size; ++i) {
        crc = static_cast<uint16_t>(crc ^ data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x0001) != 0) crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
            else crc = static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

std::vector<std::vector<uint8_t>> extract_frames(const std::vector<uint8_t>& bytes, std::size_t* leftover) {
    std::vector<std::vector<uint8_t>> frames;
    std::size_t index = 0;
    while (index + 2 < bytes.size()) {
        if (bytes[index] != 0x01) {
            ++index;
            continue;
        }
        const uint8_t function = bytes[index + 1];
        std::size_t length = 0;
        if (function == 0x06 || function == 0x03) length = 8;
        else if (function == 0x10 && index + 6 < bytes.size()) length = 9 + bytes[index + 6];
        else {
            ++index;
            continue;
        }
        if (index + length > bytes.size()) break;
        const uint16_t crc = crc16(bytes.data() + index, length - 2);
        const uint16_t got = static_cast<uint16_t>(bytes[index + length - 2] |
                                                   (static_cast<uint16_t>(bytes[index + length - 1]) << 8));
        if (crc != got) {
            ++index;
            continue;
        }
        frames.emplace_back(bytes.begin() + static_cast<std::ptrdiff_t>(index),
                            bytes.begin() + static_cast<std::ptrdiff_t>(index + length));
        index += length;
    }
    if (leftover != nullptr) *leftover = bytes.size() - index;
    return frames;
}

struct Pty {
    int master = -1;
    int slave = -1;
    std::string name;
    ~Pty() {
        if (slave >= 0) ::close(slave);
        if (master >= 0) ::close(master);
    }
};

bool open_pty(Pty* pty) {
    char name[128] = {};
    if (::openpty(&pty->master, &pty->slave, name, nullptr, nullptr) != 0) return false;
    pty->name = name;
    return !forbidden_path(pty->name);
}

}  // namespace

int main() {
    using motor::MotorSession;
    using motor::SerialPort;
    using motor::SessionStatus;
    using motor::TimeoutGate;
    using motor::to_hex;

    expect(!process_has_real_serial(), "no_real_serial_before_open");

    Pty pty;
    expect(open_pty(&pty), "open_pty");
    if (pty.master < 0) return 1;
    expect(pty.name.find("/dev/pts/") == 0, "pty_path " + pty.name);
    ::close(pty.slave);
    pty.slave = -1;

    SerialPort port;
    MotorSession session(port);
    const auto opened = session.open(pty.name);
    expect(opened.status == SessionStatus::Ok, "open_pty_slave");
    expect(!process_has_real_serial(), "no_real_serial_after_open");

    const auto init = session.initialize();
    expect(init.status == SessionStatus::Ok, "init_ok");
    const auto init_bytes = read_available(pty.master, 40);
    const auto init_frames = extract_frames(init_bytes, nullptr);
    expect(init_frames.size() == 4, "init_frame_count");
    if (init_frames.size() == 4) {
        expect(to_hex(init_frames[0]) == "0106200d000353c8", "pty_velocity_mode");
        expect(to_hex(init_frames[1]) == "0106200f000173c9", "pty_sync_mode");
        expect(to_hex(init_frames[2]) == "0106200e0008e20f", "pty_enable");
        expect(to_hex(init_frames[3]) == "011020880002040000000063a8", "pty_init_zero");
    }

    TimeoutGate gate;
    gate.reset(1.0);
    const auto speed = session.send_twist(0.25, 0.5, 1.0, &gate);
    expect(speed.status == SessionStatus::Ok, "speed_send");
    const auto speed_bytes = read_available(pty.master, 40);
    expect(to_hex(speed_bytes) == "01102088000204002fffea921e", "pty_speed_frame");

    const auto nan = session.send_twist(std::numeric_limits<double>::quiet_NaN(), 0.0, 2.0, &gate);
    expect(nan.status == SessionStatus::RejectedNonFinite, "pty_reject_nan");
    expect(read_available(pty.master, 30).empty(), "nan_writes_nothing");
    expect(gate.zero_due(std::nextafter(1.5, 2.0)), "nan_does_not_refresh");

    const auto idle = session.poll_timeout(1.5, &gate);
    expect(idle.detail == "timeout idle", "exact_boundary_no_frame");
    expect(read_available(pty.master, 20).empty(), "exact_boundary_quiet");
    const double due = std::nextafter(1.5, 2.0);
    const auto first_zero = session.poll_timeout(due, &gate);
    expect(first_zero.detail == "timeout zero", "first_timeout_zero");
    const auto second_due = std::nextafter(due + 0.5, 100.0);
    const auto second_zero = session.poll_timeout(second_due, &gate);
    expect(second_zero.detail == "timeout zero", "repeated_timeout_zero");
    const auto timeout_bytes = read_available(pty.master, 40);
    const auto timeout_frames = extract_frames(timeout_bytes, nullptr);
    expect(timeout_frames.size() == 2, "two_timeout_frames");
    if (timeout_frames.size() == 2) {
        expect(to_hex(timeout_frames[0]) == "011020880002040000000063a8", "timeout_zero_0");
        expect(to_hex(timeout_frames[1]) == "011020880002040000000063a8", "timeout_zero_1");
    }

    const auto timed_out = session.read_speed_feedback();
    expect(timed_out.kind == motor::SpeedReplyKind::Timeout, "pty_read_timeout");
    expect(timed_out.raw.empty(), "pty_timeout_raw_empty");
    expect(timed_out.elapsed_ms >= 40 && timed_out.elapsed_ms < 200, "pty_timeout_elapsed");
    expect(motor::format_speed_rx_log(timed_out).find("RX_TIMEOUT bytes=0") != std::string::npos,
           "pty_timeout_log");
    const auto request_only = read_available(pty.master, 40);
    expect(to_hex(request_only) == "010320ab0002be2b", "pty_read_request");

    std::thread reply_writer([&pty] {
        const auto request = read_until(pty.master, 80, 8);
        if (request.size() < 8) return;
        uint8_t reply[9] = {0x01, 0x03, 0x04, 0x00, 0x64, 0xFF, 0x9C, 0x00, 0x00};
        const uint16_t sum = crc16(reply, 7);
        reply[7] = static_cast<uint8_t>(sum & 0xFF);
        reply[8] = static_cast<uint8_t>((sum >> 8) & 0xFF);
        ::write(pty.master, reply, sizeof(reply));
    });
    const auto measured = session.read_speed_feedback();
    reply_writer.join();
    expect(measured.kind == motor::SpeedReplyKind::RegisterRpm, "pty_read_rpm_kind");
    expect(measured.left_register_rpm == 10.0 && measured.right_register_rpm == -10.0, "pty_read_rpm_values");

    uint8_t corrupt[9] = {0x01, 0x03, 0x04, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0x00};
    std::thread bad_crc_writer([&pty, &corrupt] {
        read_until(pty.master, 80, 8);
        ::write(pty.master, corrupt, sizeof(corrupt));
    });
    const auto crc_rejected = session.read_speed_feedback();
    bad_crc_writer.join();
    expect(crc_rejected.kind == motor::SpeedReplyKind::BadCrc, "pty_bad_crc");

    uint8_t short_reply[3] = {0x01, 0x03, 0x04};
    std::thread short_writer([&pty, &short_reply] {
        read_until(pty.master, 80, 8);
        ::write(pty.master, short_reply, sizeof(short_reply));
    });
    const auto short_rejected = session.read_speed_feedback();
    short_writer.join();
    uint8_t echoed[17] = {0x01, 0x03, 0x20, 0xAB, 0x00, 0x02, 0xBE, 0x2B,
                          0x01, 0x03, 0x04, 0x00, 0x64, 0xFF, 0x9C, 0x00, 0x00};
    const uint16_t echoed_crc = crc16(echoed + 8, 7);
    echoed[15] = static_cast<uint8_t>(echoed_crc & 0xFF);
    echoed[16] = static_cast<uint8_t>((echoed_crc >> 8) & 0xFF);
    std::thread echo_writer([&pty, &echoed] {
        read_until(pty.master, 80, 8);
        ::write(pty.master, echoed, sizeof(echoed));
    });
    const auto echoed_reply = session.read_speed_feedback();
    echo_writer.join();
    expect(echoed_reply.raw.size() == 17, "echo_plus_reply_not_truncated " + std::to_string(echoed_reply.raw.size()));
    expect(echoed_reply.kind == motor::SpeedReplyKind::ShortFrame, "echo_plus_reply_not_parsed_as_speed");
    expect(motor::format_speed_rx_log(echoed_reply).find("RX_UNEXPECTED bytes=17 raw=010320ab0002be2b010304") !=
               std::string::npos,
           "echo_plus_reply_raw_log");

    expect(short_rejected.kind == motor::SpeedReplyKind::ShortFrame, "pty_short_frame");
    expect(short_rejected.raw.size() == 3, "pty_short_raw_len");
    expect(motor::format_speed_rx_log(short_rejected).find("RX_SHORT bytes=3 raw=010304") != std::string::npos,
           "pty_short_log");

    std::thread stop_during_timeout([&session] {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        const auto started = std::chrono::steady_clock::now();
        const auto stopped = session.send_rpm(0, 0);
        const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - started)
                                .count();
        expect(stopped.status == SessionStatus::Ok, "stop_during_timeout_ok");
        expect(waited < 200, "stop_during_timeout_bounded " + std::to_string(waited));
    });
    const auto blocked_read = session.read_speed_feedback();
    stop_during_timeout.join();
    expect(blocked_read.kind == motor::SpeedReplyKind::Timeout, "stop_during_timeout_read");
    const auto stop_bytes = read_available(pty.master, 40);
    const auto stop_frames = extract_frames(stop_bytes, nullptr);
    expect(stop_frames.size() == 2, "stop_during_timeout_two_frames");
    if (stop_frames.size() == 2) {
        expect(stop_frames[0][1] == 0x03, "stop_during_timeout_read_intact");
        expect(to_hex(stop_frames[1]) == "011020880002040000000063a8", "stop_during_timeout_zero_intact");
    }

    std::vector<uint8_t> locked_request;
    std::thread held_reply([&pty, &locked_request] {
        locked_request = read_until(pty.master, 200, 8);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        uint8_t reply[9] = {0x01, 0x03, 0x04, 0x00, 0x0A, 0x00, 0x0A, 0x00, 0x00};
        const uint16_t sum = crc16(reply, 7);
        reply[7] = static_cast<uint8_t>(sum & 0xFF);
        reply[8] = static_cast<uint8_t>((sum >> 8) & 0xFF);
        ::write(pty.master, reply, sizeof(reply));
    });
    std::thread overlapping([&session] {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        session.send_rpm(3, 4);
    });
    const auto during_write = session.read_speed_feedback();
    overlapping.join();
    held_reply.join();
    const auto speed_after = read_available(pty.master, 40);
    const auto request_frames = extract_frames(locked_request, nullptr);
    const auto speed_frames = extract_frames(speed_after, nullptr);
    expect(during_write.kind == motor::SpeedReplyKind::RegisterRpm, "pty_transaction_got_reply");
    expect(request_frames.size() == 1 && request_frames[0][1] == 0x03, "pty_read_not_split");
    expect(speed_frames.size() == 1 && speed_frames[0][1] == 0x10, "pty_speed_after_read");

    session.start_reader();
    std::atomic<int> sends{0};
    std::vector<std::thread> writers;
    for (int thread_index = 0; thread_index < 4; ++thread_index) {
        writers.emplace_back([&session, &sends, thread_index] {
            for (int n = 0; n < 25; ++n) {
                const auto result = session.send_rpm(10 + thread_index, 20 + n);
                if (result.status == SessionStatus::Ok) sends.fetch_add(1);
            }
        });
    }
    std::vector<uint8_t> concurrent;
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
    while (std::chrono::steady_clock::now() < until) {
        const auto chunk = read_available(pty.master, 30);
        concurrent.insert(concurrent.end(), chunk.begin(), chunk.end());
    }
    for (auto& writer : writers) writer.join();
    session.stop_reader();
    const auto tail = read_available(pty.master, 50);
    concurrent.insert(concurrent.end(), tail.begin(), tail.end());
    std::size_t leftover = 0;
    const auto concurrent_frames = extract_frames(concurrent, &leftover);
    expect(sends.load() == 100, "concurrent_sends");
    expect(leftover == 0, "concurrent_no_torn_tail");
    expect(concurrent_frames.size() >= 100, "concurrent_frames_complete");

    const auto closed = session.shutdown();
    expect(closed.status == SessionStatus::Ok, "shutdown_ok");
    const auto close_frames = extract_frames(read_available(pty.master, 40), nullptr);
    expect(close_frames.size() == 2, "close_frame_count");
    if (close_frames.size() == 2) {
        expect(to_hex(close_frames[0]) == "011020880002040000000063a8", "close_zero");
        expect(to_hex(close_frames[1]) == "0106200e0007a20b", "close_disable");
    }
    expect(!process_has_real_serial(), "no_real_serial_after_close");

    const auto missing = session.open("/tmp/motor_pty_missing_device");
    expect(missing.status == SessionStatus::OpenFailed, "open_missing");
    expect(!process_has_real_serial(), "missing_open_no_real_serial");

    Pty dead;
    expect(open_pty(&dead), "open_dead_pty");
    ::close(dead.slave);
    dead.slave = -1;
    SerialPort dead_port;
    MotorSession dead_session(dead_port);
    expect(dead_session.open(dead.name).status == SessionStatus::Ok, "open_before_peer_drop");
    ::close(dead.master);
    dead.master = -1;
    const auto failed_write = dead_session.send_rpm(1, 1);
    expect(failed_write.status == SessionStatus::WriteFailed || failed_write.status == SessionStatus::ShortWrite,
           "write_after_peer_drop " + failed_write.detail);
    const auto failed_init = dead_session.initialize();
    expect(failed_init.status == SessionStatus::InitFailed, "init_after_peer_drop " + failed_init.detail);

    if (failures != 0) {
        std::cerr << "PTY_FAIL " << failures << "\n";
        return 1;
    }
    std::cout << "PTY_PASS\n";
    return 0;
}
