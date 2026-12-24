// Behavior matches scripts/teleop_bridge.py plus real_robot_cmd.robot_control.
// robot_init() is commented out in the Python node, so the serial port stays
// closed and no Modbus enable/mode frames are sent. Velocity is still converted
// to the sync-velocity frame that MotorController.set_sync_velocity would write
// if the port were already open.
// ~test_pty is not set by any launch file. It only opens a caller-supplied PTY
// so the frame bytes can be compared. It does not run robot_init().

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

constexpr double kPi = 3.14159265359;
constexpr double kMaxLinear = 2.0;
constexpr double kMaxAngular = 1.0;
constexpr double kWheelBase = 0.364;
constexpr double kWheelRadius = 0.0695;
constexpr double kTimeoutSec = 0.5;

int python_round(double value) {
    const double toward_zero = std::trunc(value);
    const double frac = std::fabs(value - toward_zero);
    if (frac < 0.5) {
        return static_cast<int>(toward_zero);
    }
    if (frac > 0.5) {
        return static_cast<int>(toward_zero + (value > 0.0 ? 1.0 : -1.0));
    }
    const int base = static_cast<int>(toward_zero);
    if (std::abs(base) % 2 == 0) {
        return base;
    }
    return base + (value > 0.0 ? 1 : -1);
}

void append_crc16(std::vector<uint8_t>* frame) {
    uint16_t crc = 0xFFFF;
    for (uint8_t byte : *frame) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x0001) {
                crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
            } else {
                crc = static_cast<uint16_t>(crc >> 1);
            }
        }
    }
    frame->push_back(static_cast<uint8_t>(crc & 0xFF));
    frame->push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
}

bool value_to_be(int value, uint8_t* high, uint8_t* low) {
    if (value < -32768 || value > 32767) {
        return false;
    }
    const uint16_t bits = static_cast<uint16_t>(static_cast<int16_t>(value));
    *low = static_cast<uint8_t>(bits & 0xFF);
    *high = static_cast<uint8_t>((bits >> 8) & 0xFF);
    return true;
}

std::vector<uint8_t> sync_velocity_frame(int rpm_left, int rpm_right) {
    uint8_t left_high = 0;
    uint8_t left_low = 0;
    uint8_t right_high = 0;
    uint8_t right_low = 0;
    if (!value_to_be(rpm_left, &left_high, &left_low) ||
        !value_to_be(-rpm_right, &right_high, &right_low)) {
        return {};
    }
    std::vector<uint8_t> frame = {
        0x01, 0x10, 0x20, 0x88, 0x00, 0x02, 0x04,
        left_high, left_low, right_high, right_low};
    append_crc16(&frame);
    return frame;
}

struct WheelRpm {
    int left = 0;
    int right = 0;
};

WheelRpm velocity_to_rpm(double linear, double angular) {
    linear = std::max(-kMaxLinear, std::min(kMaxLinear, linear));
    angular = std::max(-kMaxAngular, std::min(kMaxAngular, angular));
    const double v_left = linear + (angular * kWheelBase) / 2.0;
    const double v_right = linear - (angular * kWheelBase) / 2.0;
    const double scale = 60.0 / (2.0 * kPi);
    WheelRpm rpm;
    rpm.left = python_round((v_left / kWheelRadius) * scale);
    rpm.right = python_round((v_right / kWheelRadius) * scale);
    return rpm;
}

class TeleopBridge {
public:
    explicit TeleopBridge(const std::string& test_pty) {
        if (!test_pty.empty()) {
            fd_ = ::open(test_pty.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (fd_ < 0) {
                ROS_ERROR("Failed to open test PTY %s", test_pty.c_str());
            }
        }
        timeout_thread_ = std::thread(&TeleopBridge::timeout_monitor, this);
        // Python omits queue_size, so rospy keeps an unbounded queue.
        // 1000 is the practical bound used here; the test stream is far smaller.
        cmd_sub_ = nh_.subscribe("/cmd_vel", 1000, &TeleopBridge::on_cmd, this);
        ROS_INFO("Teleop bridge initialized");
    }

    ~TeleopBridge() {
        stop_.store(true);
        if (timeout_thread_.joinable()) {
            timeout_thread_.join();
        }
        update_velocity(0.0, 0.0);
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        ROS_INFO("Teleop bridge shutdown");
    }

private:
    void on_cmd(const geometry_msgs::Twist::ConstPtr& msg) {
        last_command_ = std::chrono::system_clock::now();
        timeout_active_.store(false);
        if (!update_velocity(msg->linear.x, msg->angular.z)) {
            ROS_WARN("Failed to send velocity command to robot");
        }
    }

    void timeout_monitor() {
        while (!stop_.load() && ros::ok()) {
            const auto now = std::chrono::system_clock::now();
            const double quiet = std::chrono::duration<double>(now - last_command_).count();
            if (quiet > kTimeoutSec && !timeout_active_.load()) {
                ROS_INFO("Command timeout detected, sending zero velocities");
                timeout_active_.store(true);
                if (!update_velocity(0.0, 0.0)) {
                    ROS_WARN("Failed to send timeout zero velocity command to robot");
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    bool update_velocity(double linear, double angular) {
        const WheelRpm rpm = velocity_to_rpm(linear, angular);
        const std::vector<uint8_t> frame = sync_velocity_frame(rpm.left, rpm.right);
        if (frame.empty()) {
            std::fprintf(stderr, "更新速度失败: rpm out of int16\n");
            return false;
        }
        std::lock_guard<std::mutex> lock(write_mu_);
        if (fd_ < 0) {
            std::fprintf(stderr, "电机设置同步速度命令发送失败\n");
            return false;
        }
        const ssize_t wrote = ::write(fd_, frame.data(), frame.size());
        if (wrote != static_cast<ssize_t>(frame.size())) {
            std::fprintf(stderr, "电机设置同步速度命令发送失败\n");
            return false;
        }
        std::fprintf(stderr, "电机设置同步速度命令发送成功\n");
        return true;
    }

    ros::NodeHandle nh_;
    ros::Subscriber cmd_sub_;
    int fd_ = -1;
    std::atomic<bool> stop_{false};
    std::atomic<bool> timeout_active_{false};
    std::chrono::system_clock::time_point last_command_ = std::chrono::system_clock::now();
    std::thread timeout_thread_;
    std::mutex write_mu_;
};

volatile std::sig_atomic_t g_stop = 0;

void on_stop(int) { g_stop = 1; }

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "teleop_bridge", ros::init_options::NoSigintHandler);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    ros::NodeHandle private_nh("~");
    std::string test_pty;
    private_nh.param("test_pty", test_pty, std::string(""));
    {
        TeleopBridge bridge(test_pty);
        ros::Rate rate(50);
        while (ros::ok() && !g_stop) {
            ros::spinOnce();
            rate.sleep();
        }
    }
    return 0;
}
