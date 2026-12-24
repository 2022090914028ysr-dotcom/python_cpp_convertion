// CSV bridge matching scripts/serial_cmd_vel_imu_bridge.py.
// This is the dual-PC text protocol. It is not the Modbus motor protocol
// used by velocity_subscriber or real_robot_cmd.MotorController.
// Shutdown does not write a zero CMD_VEL line. That matches Python and is
// recorded as an actuator risk; a later change can add the zero separately.
//
// The PTY is full duplex, so read and write are separate syscalls.
// fd_mu_ only covers the descriptor value. It is never held across poll,
// read, write, or tcdrain. tx_mu_ covers the outbound queue; only the writer
// thread touches the port, so CSV order follows that queue. The reader keeps
// its line buffer on the stack. There is no reconnect loop.

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/String.h>

#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void on_stop(int) { g_stop = 1; }

std::string format_float(double value) {
    if (std::isnan(value)) {
        return "NaN";
    }
    if (std::isinf(value)) {
        return value > 0.0 ? "Infinity" : "-Infinity";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.16g", value);
    std::string text(buf);
    if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
        text.find('E') == std::string::npos) {
        text += ".0";
    }
    return text;
}

struct Json {
    enum Type { NUL, BOOL, INT, FLOAT, STR, ARR, OBJ } type = NUL;
    bool b = false;
    long long i = 0;
    double f = 0.0;
    std::string s;
    std::vector<Json> a;
    std::vector<std::pair<std::string, Json>> o;

    const Json* find(const std::string& key) const {
        for (const auto& item : o) {
            if (item.first == key) {
                return &item.second;
            }
        }
        return nullptr;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& text) : text_(text) {}

    Json parse() {
        Json value = parse_value();
        skip();
        if (index_ != text_.size()) {
            throw std::runtime_error("trailing json");
        }
        return value;
    }

private:
    const std::string& text_;
    size_t index_ = 0;

    void skip() {
        while (index_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[index_]))) {
            ++index_;
        }
    }

    char peek() {
        skip();
        if (index_ >= text_.size()) {
            throw std::runtime_error("unexpected end");
        }
        return text_[index_];
    }

    Json parse_value() {
        const char c = peek();
        if (c == '{') return parse_object();
        if (c == '[') return parse_array();
        if (c == '"') return parse_string();
        if (c == 't' || c == 'f') return parse_bool();
        if (c == 'n') return parse_null();
        return parse_number();
    }

    Json parse_object() {
        expect('{');
        Json value;
        value.type = Json::OBJ;
        skip();
        if (peek() == '}') {
            ++index_;
            return value;
        }
        while (true) {
            Json key = parse_string();
            expect(':');
            value.o.emplace_back(key.s, parse_value());
            skip();
            if (peek() == ',') {
                ++index_;
                continue;
            }
            expect('}');
            break;
        }
        return value;
    }

    Json parse_array() {
        expect('[');
        Json value;
        value.type = Json::ARR;
        skip();
        if (peek() == ']') {
            ++index_;
            return value;
        }
        while (true) {
            value.a.push_back(parse_value());
            skip();
            if (peek() == ',') {
                ++index_;
                continue;
            }
            expect(']');
            break;
        }
        return value;
    }

    Json parse_string() {
        expect('"');
        Json value;
        value.type = Json::STR;
        while (index_ < text_.size()) {
            const unsigned char c = static_cast<unsigned char>(text_[index_++]);
            if (c == '"') {
                return value;
            }
            if (c != '\\') {
                value.s.push_back(static_cast<char>(c));
                continue;
            }
            if (index_ >= text_.size()) {
                throw std::runtime_error("bad escape");
            }
            const char esc = text_[index_++];
            switch (esc) {
            case '"':
            case '\\':
            case '/':
                value.s.push_back(esc);
                break;
            case 'b': value.s.push_back('\b'); break;
            case 'f': value.s.push_back('\f'); break;
            case 'n': value.s.push_back('\n'); break;
            case 'r': value.s.push_back('\r'); break;
            case 't': value.s.push_back('\t'); break;
            case 'u': {
                if (index_ + 4 > text_.size()) {
                    throw std::runtime_error("bad unicode");
                }
                int code = 0;
                for (int n = 0; n < 4; ++n) {
                    const char h = text_[index_++];
                    code <<= 4;
                    if (h >= '0' && h <= '9') code += h - '0';
                    else if (h >= 'a' && h <= 'f') code += h - 'a' + 10;
                    else if (h >= 'A' && h <= 'F') code += h - 'A' + 10;
                    else throw std::runtime_error("bad unicode");
                }
                append_utf8(&value.s, code);
                break;
            }
            default:
                throw std::runtime_error("bad escape");
            }
        }
        throw std::runtime_error("unterminated string");
    }

    Json parse_bool() {
        Json value;
        value.type = Json::BOOL;
        if (text_.compare(index_, 4, "true") == 0) {
            index_ += 4;
            value.b = true;
            return value;
        }
        if (text_.compare(index_, 5, "false") == 0) {
            index_ += 5;
            value.b = false;
            return value;
        }
        throw std::runtime_error("bad bool");
    }

    Json parse_null() {
        if (text_.compare(index_, 4, "null") != 0) {
            throw std::runtime_error("bad null");
        }
        index_ += 4;
        Json value;
        value.type = Json::NUL;
        return value;
    }

    Json parse_number() {
        const size_t start = index_;
        if (text_[index_] == '-') {
            ++index_;
        }
        if (index_ >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[index_]))) {
            throw std::runtime_error("bad number");
        }
        while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
            ++index_;
        }
        bool is_float = false;
        if (index_ < text_.size() && text_[index_] == '.') {
            is_float = true;
            ++index_;
            while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
                ++index_;
            }
        }
        if (index_ < text_.size() && (text_[index_] == 'e' || text_[index_] == 'E')) {
            is_float = true;
            ++index_;
            if (index_ < text_.size() && (text_[index_] == '+' || text_[index_] == '-')) {
                ++index_;
            }
            while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
                ++index_;
            }
        }
        const std::string token = text_.substr(start, index_ - start);
        Json value;
        if (!is_float) {
            value.type = Json::INT;
            value.i = std::stoll(token);
            return value;
        }
        value.type = Json::FLOAT;
        value.f = std::stod(token);
        return value;
    }

    void expect(char c) {
        if (peek() != c) {
            throw std::runtime_error("expected delimiter");
        }
        ++index_;
    }

    static void append_utf8(std::string* out, int code) {
        if (code < 0x80) {
            out->push_back(static_cast<char>(code));
        } else if (code < 0x800) {
            out->push_back(static_cast<char>(0xC0 | (code >> 6)));
            out->push_back(static_cast<char>(0x80 | (code & 0x3F)));
        } else {
            out->push_back(static_cast<char>(0xE0 | (code >> 12)));
            out->push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
            out->push_back(static_cast<char>(0x80 | (code & 0x3F)));
        }
    }
};

std::string dump_string(const std::string& text) {
    std::string out = "\"";
    for (size_t n = 0; n < text.size();) {
        const unsigned char c = static_cast<unsigned char>(text[n]);
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\b') out += "\\b";
        else if (c == '\f') out += "\\f";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
        } else if (c < 0x80) {
            out.push_back(static_cast<char>(c));
        } else {
            int code = c;
            int need = 0;
            if ((c & 0xE0) == 0xC0) { code = c & 0x1F; need = 1; }
            else if ((c & 0xF0) == 0xE0) { code = c & 0x0F; need = 2; }
            else if ((c & 0xF8) == 0xF0) { code = c & 0x07; need = 3; }
            for (int k = 0; k < need && n + 1 < text.size(); ++k) {
                ++n;
                code = (code << 6) | (static_cast<unsigned char>(text[n]) & 0x3F);
            }
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", code & 0xFFFF);
            out += buf;
        }
        ++n;
    }
    out.push_back('"');
    return out;
}

std::string dump_json(const Json& value) {
    switch (value.type) {
    case Json::NUL: return "null";
    case Json::BOOL: return value.b ? "true" : "false";
    case Json::INT: return std::to_string(value.i);
    case Json::FLOAT: return format_float(value.f);
    case Json::STR: return dump_string(value.s);
    case Json::ARR: {
        std::string out = "[";
        for (size_t n = 0; n < value.a.size(); ++n) {
            if (n) out.push_back(',');
            out += dump_json(value.a[n]);
        }
        out.push_back(']');
        return out;
    }
    case Json::OBJ: {
        std::string out = "{";
        for (size_t n = 0; n < value.o.size(); ++n) {
            if (n) out.push_back(',');
            out += dump_string(value.o[n].first);
            out.push_back(':');
            out += dump_json(value.o[n].second);
        }
        out.push_back('}');
        return out;
    }
    }
    return "null";
}

std::string python_str(const Json& value) {
    switch (value.type) {
    case Json::NUL: return "None";
    case Json::BOOL: return value.b ? "True" : "False";
    case Json::INT: return std::to_string(value.i);
    case Json::FLOAT: return format_float(value.f);
    case Json::STR: return value.s;
    default: return dump_json(value);
    }
}

std::string ascii_ignore(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if (c < 128) {
            out.push_back(static_cast<char>(c));
        }
    }
    return out;
}

std::string strip_copy(const std::string& text) {
    size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return text.substr(begin, end - begin);
}

speed_t baud_flag(int baud) {
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: return B115200;
    }
}

class SerialBridge {
public:
    bool start(std::string* error) {
        ros::NodeHandle pnh("~");
        pnh.param("serial_port", port_, std::string("/dev/ttyS1"));
        pnh.param("baudrate", baudrate_, 460800);
        pnh.param("serial_timeout", serial_timeout_, 0.02);
        pnh.param("cmd_send_rate_hz", cmd_send_rate_hz_, 30.0);
        pnh.param("tx_queue_size", tx_queue_size_, 200);
        pnh.param("serial_flush_interval", serial_flush_interval_, 0.05);
        pnh.param("cmd_vel_topic", cmd_topic_, std::string("/cmd_vel"));
        pnh.param("button_topic", button_topic_, std::string("/app_controller/button"));
        pnh.param("imu_topic", imu_topic_, std::string("/imu"));
        pnh.param("event_topic", event_topic_, std::string("/nav_serial/event"));
        pnh.param("imu_frame_id", imu_frame_id_, std::string("imu_link"));
        pnh.param("imu_time_offset", imu_time_offset_, 0.12);
        pnh.param("imu_min_dt", imu_min_dt_, 0.001);
        pnh.param("imu_max_future", imu_max_future_, 0.2);
        pnh.param("prefer_device_stamp", prefer_device_stamp_, true);
        pnh.param("nav_json_protocol", nav_json_protocol_, std::string("xrobot-nav-jsonl-v1"));
        pnh.param("verbose", verbose_, false);

        fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            *error = std::string(std::strerror(errno));
            ROS_ERROR("Failed to open serial port %s: %s", port_.c_str(), error->c_str());
            return false;
        }
        termios tio;
        if (tcgetattr(fd_, &tio) == 0) {
            cfmakeraw(&tio);
            const speed_t speed = baud_flag(baudrate_);
            cfsetispeed(&tio, speed);
            cfsetospeed(&tio, speed);
            tio.c_cc[VMIN] = 0;
            tio.c_cc[VTIME] = 0;
            tcsetattr(fd_, TCSANOW, &tio);
        }
        ROS_INFO("Opened serial port %s @ %d", port_.c_str(), baudrate_);

        imu_pub_ = nh_.advertise<sensor_msgs::Imu>(imu_topic_, 50);
        event_pub_ = nh_.advertise<std_msgs::String>(event_topic_, 50);
        cmd_sub_ = nh_.subscribe(cmd_topic_, 50, &SerialBridge::on_cmd, this);
        button_sub_ = nh_.subscribe(button_topic_, 50, &SerialBridge::on_button, this);
        running_.store(true);
        writer_ = std::thread(&SerialBridge::writer_loop, this);
        reader_ = std::thread(&SerialBridge::reader_loop, this);
        ROS_INFO(
            "serial_cmd_vel_imu_bridge running: IMU/cmd_vel/button/event over %s (offset=%.3fs, min_dt=%.4fs)",
            port_.c_str(), imu_time_offset_, imu_min_dt_);
        return true;
    }

    void shutdown() {
        running_.store(false);
        queue_cv_.notify_all();
        stop_cv_.notify_all();
        ROS_INFO("Shutting down serial_cmd_vel_imu_bridge...");
        if (reader_.joinable()) {
            reader_.join();
        }
        if (writer_.joinable()) {
            writer_.join();
        }
        std::lock_guard<std::mutex> lock(fd_mu_);
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
            ROS_INFO("Closed serial port %s", port_.c_str());
        }
    }

private:
    struct Item {
        std::string type;
        std::string payload;
    };

    void on_cmd(const geometry_msgs::Twist::ConstPtr& msg) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "CMD_VEL,%.6f,%.6f,%.6f\n",
                      msg->linear.x, msg->linear.y, msg->angular.z);
        if (verbose_) {
            ROS_INFO_THROTTLE(0.5,
                "[serial_cmd_vel_imu_bridge] Forwarding cmd_vel: vx=%.3f vy=%.3f w=%.3f as '%s'",
                msg->linear.x, msg->linear.y, msg->angular.z, strip_copy(buf).c_str());
        }
        enqueue("cmd", buf);
    }

    void on_button(const std_msgs::Int32MultiArray::ConstPtr& msg) {
        if (msg->data.size() < 2) {
            return;
        }
        const int button_id = msg->data[0];
        const int event_type = msg->data[1];
        const std::string line = "BUTTON," + std::to_string(button_id) + "," +
                                 std::to_string(event_type) + "\n";
        enqueue("button", line);
        if (verbose_) {
            ROS_INFO_THROTTLE(0.5,
                "[serial_cmd_vel_imu_bridge] Forwarding button: id=%d event=%d as '%s'",
                button_id, event_type, strip_copy(line).c_str());
        }
    }

    void enqueue(const std::string& type, const std::string& payload) {
        std::lock_guard<std::mutex> lock(queue_mu_);
        if (tx_queue_size_ <= 0 || static_cast<int>(queue_.size()) < tx_queue_size_) {
            queue_.push_back(Item{type, payload});
            queue_cv_.notify_one();
            return;
        }
        if (type == "cmd") {
            if (!queue_.empty()) {
                queue_.pop_front();
            }
            if (tx_queue_size_ <= 0 || static_cast<int>(queue_.size()) < tx_queue_size_) {
                queue_.push_back(Item{type, payload});
                queue_cv_.notify_one();
            }
        } else {
            ROS_WARN_THROTTLE(2.0, "TX queue full, dropping non-cmd message");
        }
    }

    void writer_loop() {
        const double period = cmd_send_rate_hz_ > 0.0 ? 1.0 / cmd_send_rate_hz_ : 0.0;
        std::string pending;
        bool have_pending = false;
        auto next_cmd = std::chrono::steady_clock::now();
        auto last_flush = next_cmd;
        while (running_.load()) {
            Item item;
            bool got = false;
            {
                std::unique_lock<std::mutex> lock(queue_mu_);
                queue_cv_.wait_for(lock, std::chrono::milliseconds(20), [&] {
                    return !queue_.empty() || !running_.load();
                });
                if (!queue_.empty()) {
                    item = queue_.front();
                    queue_.pop_front();
                    got = true;
                }
            }
            if (got) {
                if (item.type == "cmd") {
                    pending = item.payload;
                    have_pending = true;
                } else {
                    write_port(item.payload);
                }
            }
            const auto now = std::chrono::steady_clock::now();
            if (have_pending && now >= next_cmd) {
                write_port(pending);
                have_pending = false;
                next_cmd = period > 0.0 ? now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(period)) : now;
            }
            const double since_flush = std::chrono::duration<double>(now - last_flush).count();
            if (since_flush >= serial_flush_interval_) {
                flush_port();
                last_flush = now;
            }
        }
    }

    int copy_fd() {
        std::lock_guard<std::mutex> lock(fd_mu_);
        return fd_;
    }

    void wait_for_stop(double seconds) {
        std::unique_lock<std::mutex> lock(stop_mu_);
        stop_cv_.wait_for(lock, std::chrono::duration<double>(seconds), [this] {
            return !running_.load();
        });
    }

    void write_port(const std::string& payload) {
        const int fd = copy_fd();
        if (fd < 0) {
            ROS_WARN_THROTTLE(5.0, "Serial not open, cannot send message");
            return;
        }
        const char* data = payload.data();
        size_t left = payload.size();
        while (left > 0) {
            pollfd wait_write;
            wait_write.fd = fd;
            wait_write.events = POLLOUT;
            wait_write.revents = 0;
            const int ready = ::poll(&wait_write, 1, 50);
            if (ready <= 0) {
                ROS_ERROR_THROTTLE(5.0, "Error writing to serial: %s",
                                   ready == 0 ? "timeout" : std::strerror(errno));
                return;
            }
            const ssize_t wrote = ::write(fd, data, left);
            if (wrote < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    continue;
                }
                ROS_ERROR_THROTTLE(5.0, "Error writing to serial: %s", std::strerror(errno));
                return;
            }
            data += wrote;
            left -= static_cast<size_t>(wrote);
        }
    }

    void flush_port() {
        const int fd = copy_fd();
        if (fd < 0 || !running_.load()) {
            return;
        }
        // Same call as pyserial flush(). The descriptor lock is not held.
        if (tcdrain(fd) != 0 && errno != EINTR) {
            ROS_WARN_THROTTLE(5.0, "Error flushing serial: %s", std::strerror(errno));
        }
    }

    void reader_loop() {
        while (running_.load()) {
            std::string raw;
            bool eof = false;
            bool error = false;
            const int fd = copy_fd();
            if (fd < 0) {
                error = true;
            } else {
                raw = read_line(fd, &eof, &error);
            }
            if (error) {
                ROS_WARN_THROTTLE(2.0, "Error in serial reader loop: %s", std::strerror(errno));
                wait_for_stop(0.1);
                continue;
            }
            if (eof && raw.empty()) {
                // Python readline returns immediately and the loop spins.
                // Waiting on the stop condition keeps the thread joinable
                // without polling the port.
                if (!peer_closed_) {
                    ROS_WARN("Serial peer closed");
                    peer_closed_ = true;
                }
                wait_for_stop(serial_timeout_ > 0.0 ? serial_timeout_ : 0.02);
                continue;
            }
            if (raw.empty()) {
                continue;
            }
            const std::string line = strip_copy(ascii_ignore(raw));
            if (line.empty()) {
                continue;
            }
            if (line.compare(0, 4, "IMU,") == 0) {
                handle_imu(line);
            } else if (!line.empty() && line[0] == '{') {
                handle_json(line);
            }
        }
    }

    std::string read_line(int fd, bool* eof, bool* error) {
        std::string line;
        const int timeout_ms = std::max(0, static_cast<int>(serial_timeout_ * 1000.0));
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (running_.load()) {
            const auto now = std::chrono::steady_clock::now();
            int wait_ms = 0;
            if (now < deadline) {
                wait_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            }
            pollfd pfd;
            pfd.fd = fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            const int polled = ::poll(&pfd, 1, wait_ms);
            if (polled < 0) {
                if (errno == EINTR) {
                    continue;
                }
                *error = true;
                return line;
            }
            if (polled == 0) {
                return line;
            }
            if (pfd.revents & POLLHUP) {
                *eof = true;
                return line;
            }
            if (pfd.revents & (POLLERR | POLLNVAL)) {
                *error = true;
                return line;
            }
            char byte = 0;
            const ssize_t got = ::read(fd, &byte, 1);
            if (got == 0) {
                *eof = true;
                return line;
            }
            if (got < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    if ((pfd.revents & POLLHUP) ||
                        std::chrono::steady_clock::now() >= deadline) {
                        if (pfd.revents & POLLHUP) {
                            *eof = true;
                        }
                        return line;
                    }
                    continue;
                }
                *error = true;
                return line;
            }
            line.push_back(byte);
            if (byte == '\n') {
                return line;
            }
        }
        return line;
    }

    void handle_imu(const std::string& line) {
        std::vector<std::string> parts;
        std::stringstream stream(line);
        std::string part;
        while (std::getline(stream, part, ',')) {
            parts.push_back(part);
        }
        if (!line.empty() && line.back() == ',') {
            parts.emplace_back();
        }
        if (parts.size() < 10) {
            ROS_WARN_THROTTLE(5.0, "Invalid IMU line: %s", line.c_str());
            return;
        }
        double values[9];
        for (int n = 0; n < 9; ++n) {
            char* end = nullptr;
            values[n] = std::strtod(parts[n + 1].c_str(), &end);
            if (end == parts[n + 1].c_str()) {
                ROS_WARN_THROTTLE(5.0, "Failed to parse IMU line: %s", line.c_str());
                return;
            }
        }
        bool have_device = false;
        double device_stamp = 0.0;
        if (parts.size() >= 11) {
            char* end = nullptr;
            const double maybe = std::strtod(parts.back().c_str(), &end);
            if (end != parts.back().c_str() && maybe > 1e5) {
                have_device = true;
                device_stamp = maybe;
            }
        }
        sensor_msgs::Imu msg;
        msg.header.stamp = imu_stamp(have_device, device_stamp);
        msg.header.frame_id = imu_frame_id_;
        msg.linear_acceleration.x = values[0];
        msg.linear_acceleration.y = values[1];
        msg.linear_acceleration.z = values[2];
        msg.angular_velocity.x = values[3];
        msg.angular_velocity.y = values[4];
        msg.angular_velocity.z = values[5];
        const double roll = values[6];
        const double pitch = values[7];
        const double yaw = values[8];
        const double cr = std::cos(roll * 0.5);
        const double sr = std::sin(roll * 0.5);
        const double cp = std::cos(pitch * 0.5);
        const double sp = std::sin(pitch * 0.5);
        const double cy = std::cos(yaw * 0.5);
        const double sy = std::sin(yaw * 0.5);
        msg.orientation.w = cr * cp * cy + sr * sp * sy;
        msg.orientation.x = sr * cp * cy - cr * sp * sy;
        msg.orientation.y = cr * sp * cy + sr * cp * sy;
        msg.orientation.z = cr * cp * sy - sr * sp * cy;
        const double gyro[9] = {1e-4, 0, 0, 0, 1e-4, 0, 0, 0, 1e-4};
        const double accel[9] = {1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1e-3};
        for (int n = 0; n < 9; ++n) {
            msg.angular_velocity_covariance[n] = gyro[n];
            msg.linear_acceleration_covariance[n] = accel[n];
            msg.orientation_covariance[n] = gyro[n];
        }
        imu_pub_.publish(msg);
    }

    ros::Time imu_stamp(bool have_device, double device_stamp) {
        ros::Time stamp = (prefer_device_stamp_ && have_device)
            ? ros::Time(device_stamp)
            : ros::Time::now();
        stamp += ros::Duration(imu_time_offset_);
        const ros::Time max_future = ros::Time::now() + ros::Duration(imu_max_future_);
        if (stamp > max_future) {
            stamp = max_future;
        }
        if (have_last_stamp_ && stamp <= last_imu_stamp_) {
            stamp = last_imu_stamp_ + ros::Duration(imu_min_dt_);
        }
        last_imu_stamp_ = stamp;
        have_last_stamp_ = true;
        return stamp;
    }

    void handle_json(const std::string& line) {
        Json payload;
        try {
            payload = JsonParser(line).parse();
        } catch (const std::exception&) {
            ROS_WARN_THROTTLE(5.0, "Failed to parse JSON line: %s", line.c_str());
            return;
        }
        if (payload.type != Json::OBJ) {
            return;
        }
        const Json* protocol_value = payload.find("protocol");
        const std::string protocol = protocol_value ? python_str(*protocol_value) : "";
        if (!protocol.empty() && protocol != nav_json_protocol_) {
            return;
        }
        const Json* type_value = payload.find("msg_type");
        std::string msg_type = type_value ? python_str(*type_value) : "";
        for (char& c : msg_type) {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        if (msg_type != "event") {
            return;
        }
        Json event;
        event.type = Json::OBJ;
        auto add_str = [&](const std::string& key, const std::string& text) {
            Json item;
            item.type = Json::STR;
            item.s = text;
            event.o.emplace_back(key, item);
        };
        add_str("protocol", protocol);
        add_str("msg_type", "event");
        const Json* subtype = payload.find("subtype");
        add_str("subtype", subtype ? python_str(*subtype) : "UNKNOWN");
        const Json* timestamp = payload.find("timestamp");
        event.o.emplace_back("timestamp", timestamp ? *timestamp : Json());
        const Json* seq = payload.find("seq");
        event.o.emplace_back("seq", seq ? *seq : Json());
        const Json* source = payload.find("source");
        if (source) {
            event.o.emplace_back("source", *source);
        } else {
            add_str("source", "unknown");
        }
        const Json* data = payload.find("data");
        if (data) {
            event.o.emplace_back("data", *data);
        } else {
            Json empty;
            empty.type = Json::OBJ;
            event.o.emplace_back("data", empty);
        }
        std_msgs::String msg;
        msg.data = dump_json(event);
        event_pub_.publish(msg);
        if (verbose_) {
            ROS_INFO_THROTTLE(0.5,
                "[serial_cmd_vel_imu_bridge] Received Nav event: subtype=%s data=%s",
                subtype ? python_str(*subtype).c_str() : "UNKNOWN",
                data ? dump_json(*data).c_str() : "{}");
        }
    }

    ros::NodeHandle nh_;
    ros::Publisher imu_pub_;
    ros::Publisher event_pub_;
    ros::Subscriber cmd_sub_;
    ros::Subscriber button_sub_;
    std::string port_;
    int baudrate_ = 460800;
    double serial_timeout_ = 0.02;
    double cmd_send_rate_hz_ = 30.0;
    int tx_queue_size_ = 200;
    double serial_flush_interval_ = 0.05;
    std::string cmd_topic_;
    std::string button_topic_;
    std::string imu_topic_;
    std::string event_topic_;
    std::string imu_frame_id_;
    double imu_time_offset_ = 0.12;
    double imu_min_dt_ = 0.001;
    double imu_max_future_ = 0.2;
    bool prefer_device_stamp_ = true;
    std::string nav_json_protocol_;
    bool verbose_ = false;
    int fd_ = -1;
    std::mutex fd_mu_;
    std::mutex stop_mu_;
    std::condition_variable stop_cv_;
    std::mutex queue_mu_;
    std::condition_variable queue_cv_;
    std::deque<Item> queue_;
    std::atomic<bool> running_{false};
    std::thread reader_;
    std::thread writer_;
    bool have_last_stamp_ = false;
    ros::Time last_imu_stamp_;
    bool peer_closed_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "serial_cmd_vel_imu_bridge", ros::init_options::NoSigintHandler);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    SerialBridge bridge;
    std::string error;
    if (!bridge.start(&error)) {
        ROS_ERROR("serial_cmd_vel_imu_bridge failed to start: %s", error.c_str());
        std::fprintf(stderr, "serial_cmd_vel_imu_bridge failed to start: %s\n", error.c_str());
        return 0;
    }
    ROS_INFO("serial_cmd_vel_imu_bridge is running");
    ros::Rate rate(50);
    while (ros::ok() && !g_stop) {
        ros::spinOnce();
        rate.sleep();
    }
    bridge.shutdown();
    return 0;
}
