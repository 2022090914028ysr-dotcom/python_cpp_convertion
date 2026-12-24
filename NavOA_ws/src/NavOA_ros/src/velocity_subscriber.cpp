// Motor serial node. Finite /cmd_vel behavior matches scripts/velocity_subscriber.py.
// Non-finite commands are rejected and do not refresh the timeout. This process
// cannot stop the motors after a crash, SIGKILL, serial disconnect, or driver loss.

#include "motor_session.hpp"

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

double wall_now() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

bool forbidden_device(const std::string& path) {
    return path.find("ttyS") != std::string::npos || path.find("ttyUSB") != std::string::npos ||
           path.find("ttyAMA") != std::string::npos || path.find("ttyACM") != std::string::npos;
}

const char* status_name(motor::SessionStatus status) {
    switch (status) {
        case motor::SessionStatus::Ok: return "ok";
        case motor::SessionStatus::OpenFailed: return "open_failed";
        case motor::SessionStatus::InitFailed: return "init_failed";
        case motor::SessionStatus::WriteFailed: return "write_failed";
        case motor::SessionStatus::ShortWrite: return "short_write";
        case motor::SessionStatus::NotOpen: return "not_open";
        case motor::SessionStatus::RejectedNonFinite: return "rejected_non_finite";
        case motor::SessionStatus::RpmOverflow: return "rpm_overflow";
    }
    return "unknown";
}

class VelocitySubscriberNode {
public:
    explicit VelocitySubscriberNode(ros::NodeHandle& node, ros::NodeHandle& private_node)
        : session_(port_) {
        std::string port_path;
        private_node.param("serial_port", port_path, std::string("/dev/ttyACM0"));
        const char* guard = std::getenv("MOTOR_FORBID_REAL");
        if (guard != nullptr && guard[0] == '1' && forbidden_device(port_path)) {
            ROS_FATAL("Refusing real serial device %s while MOTOR_FORBID_REAL=1", port_path.c_str());
            throw std::runtime_error("refusing real serial device");
        }
        const motor::SessionResult opened = session_.open(port_path);
        if (opened.status != motor::SessionStatus::Ok) {
            ROS_ERROR("Serial open failed (%s): %s", status_name(opened.status), opened.detail.c_str());
            throw std::runtime_error(opened.detail);
        }
        ROS_INFO("Serial opened: %s 115200 8N1", port_path.c_str());
        const motor::SessionResult init = session_.initialize();
        if (init.status != motor::SessionStatus::Ok) {
            ROS_ERROR("Motor init failed (%s): %s", status_name(init.status), init.detail.c_str());
            throw std::runtime_error(init.detail);
        }
        ROS_INFO("Motor initialized");
        gate_.reset(wall_now());
        session_.start_reader();
        timeout_thread_ = std::thread([this] { timeout_loop(); });
        subscriber_ = node.subscribe("/cmd_vel", 10, &VelocitySubscriberNode::on_cmd, this);
        ROS_INFO("velocity_subscriber started");
    }

    ~VelocitySubscriberNode() { close_motors(); }

private:
    void on_cmd(const geometry_msgs::Twist::ConstPtr& message) {
        const double linear_x = message->linear.x;
        const double angular_z = message->angular.z;
        if (!std::isfinite(linear_x) || !std::isfinite(angular_z)) {
            ROS_WARN("Rejected non-finite velocity linear_x=%f angular_z=%f", linear_x, angular_z);
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (link_lost_) {
            ROS_ERROR("Dropped velocity linear_x=%.3f angular_z=%.3f because the serial link already failed",
                      linear_x, angular_z);
            return;
        }
        const motor::SessionResult sent = session_.send_twist(linear_x, angular_z, wall_now(), &gate_);
        if (sent.status == motor::SessionStatus::Ok) {
            ROS_INFO("Serial write accepted linear_x=%.3f angular_z=%.3f; kernel accepted the bytes, no drive reply checked",
                     linear_x, angular_z);
        } else {
            link_lost_ = true;
            ROS_ERROR("Serial write failed (%s): %s. Command was not accepted by the kernel.",
                      status_name(sent.status), sent.detail.c_str());
        }
    }

    void log_speed_reply() {
        const motor::MotorSession::SpeedReplySnapshot snap = session_.latest_speed_reply();
        if (snap.sequence == logged_reply_sequence_) return;
        logged_reply_sequence_ = snap.sequence;
        const std::string line = motor::format_speed_rx_log(snap.reply);
        if (snap.reply.kind == motor::SpeedReplyKind::RegisterRpm) {
            ROS_INFO("%s", line.c_str());
        } else if (snap.reply.kind == motor::SpeedReplyKind::IoFailure) {
            ROS_ERROR("%s", line.c_str());
        } else {
            ROS_WARN("%s", line.c_str());
        }
    }

    void timeout_loop() {
        while (running_) {
            log_speed_reply();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (link_lost_) {
                    continue;
                }
                const motor::SessionResult polled = session_.poll_timeout(wall_now(), &gate_);
                if (polled.detail == "timeout zero") {
                    ROS_INFO("Command timeout wrote a zero-velocity frame; delivery to the chassis is not confirmed");
                } else if (polled.status != motor::SessionStatus::Ok) {
                    link_lost_ = true;
                    ROS_ERROR("Timeout write failed (%s): %s", status_name(polled.status), polled.detail.c_str());
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void close_motors() {
        if (!running_.exchange(false) && !port_.is_open()) return;
        if (timeout_thread_.joinable()) timeout_thread_.join();
        if (!port_.is_open()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        const double now = wall_now();
        const motor::SessionResult first = session_.send_twist(0.0, 0.0, now, &gate_);
        const motor::SessionResult second = session_.send_twist(0.0, 0.0, now, &gate_);
        const motor::SessionResult closed = session_.shutdown();
        if (first.status == motor::SessionStatus::Ok && second.status == motor::SessionStatus::Ok &&
            closed.status == motor::SessionStatus::Ok) {
            ROS_INFO("Shutdown writes of zero velocity and disable returned from write(); chassis stop is not confirmed");
        } else {
            ROS_ERROR("Shutdown stop was not accepted by the serial device (%s / %s / %s): %s | %s | %s. Chassis stop is not confirmed",
                      status_name(first.status), status_name(second.status), status_name(closed.status),
                      first.detail.c_str(), second.detail.c_str(), closed.detail.c_str());
        }
    }

    motor::SerialPort port_;
    motor::MotorSession session_;
    motor::TimeoutGate gate_;
    std::mutex mutex_;
    std::atomic<bool> running_{true};
    bool link_lost_ = false;
    std::thread timeout_thread_;
    ros::Subscriber subscriber_;
    std::uint64_t logged_reply_sequence_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "velocity_subscriber");
    ros::NodeHandle node;
    ros::NodeHandle private_node("~");
    try {
        VelocitySubscriberNode subscriber(node, private_node);
        ros::spin();
    } catch (const std::exception& error) {
        ROS_ERROR("velocity_subscriber stopped: %s", error.what());
        return 1;
    }
    return 0;
}
