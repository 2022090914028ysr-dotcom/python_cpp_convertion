// Selection matches scripts/imu_mux.py. secondary_topic is intentionally unread.

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace imu_mux {

// True when an incoming fallback sample must be dropped.
// Fallback is forwarded only when this is false: primary has never arrived,
// or the time since that arrival is strictly greater than timeout.
bool prefer_primary(bool have_primary, double elapsed_sec, double timeout_sec) {
    if (!have_primary) {
        return false;
    }
    return elapsed_sec <= timeout_sec;
}

}  // namespace imu_mux

#ifdef IMU_MUX_LOGIC_TEST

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

}  // namespace

int main() {
    const double timeout = 0.2;
    expect(!imu_mux::prefer_primary(false, 0.0, timeout), "never_received");
    expect(!imu_mux::prefer_primary(false, 10.0, timeout), "never_received_ignores_elapsed");
    expect(imu_mux::prefer_primary(true, 0.0, timeout), "just_received");
    expect(imu_mux::prefer_primary(true, std::nextafter(timeout, 0.0), timeout), "below_timeout");
    expect(imu_mux::prefer_primary(true, timeout, timeout), "equal_timeout_keeps_primary");
    expect(!imu_mux::prefer_primary(true, std::nextafter(timeout, 1.0), timeout), "above_timeout");
    expect(imu_mux::prefer_primary(true, -0.01, timeout), "backward_time_keeps_primary");
    if (failures != 0) {
        std::cerr << "LOGIC_FAIL " << failures << "\n";
        return 1;
    }
    std::cout << "LOGIC_PASS\n";
    return 0;
}

#else

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

class ImuMuxNode {
public:
    ImuMuxNode() : private_node_("~") {
        private_node_.param("primary_topic", primary_topic_, std::string("/imu_serial"));
        private_node_.param("fallback_topic", fallback_topic_, std::string("/imu"));
        private_node_.param("output_topic", output_topic_, std::string("/imu_mux"));
        private_node_.param("timeout", timeout_sec_, 0.2);
        publisher_ = node_.advertise<sensor_msgs::Imu>(output_topic_, 50);
        primary_sub_ = node_.subscribe(primary_topic_, 50, &ImuMuxNode::on_primary, this);
        fallback_sub_ = node_.subscribe(fallback_topic_, 50, &ImuMuxNode::on_fallback, this);
        ROS_INFO("imu_mux running: primary=%s, fallback=%s, output=%s, timeout=%.3fs",
                 primary_topic_.c_str(), fallback_topic_.c_str(), output_topic_.c_str(), timeout_sec_);
    }

private:
    void on_primary(const sensor_msgs::Imu::ConstPtr& message) {
        have_primary_ = true;
        last_primary_ = ros::Time::now();
        publisher_.publish(message);
    }

    void on_fallback(const sensor_msgs::Imu::ConstPtr& message) {
        const double elapsed = have_primary_ ? (ros::Time::now() - last_primary_).toSec() : 0.0;
        if (!imu_mux::prefer_primary(have_primary_, elapsed, timeout_sec_)) {
            publisher_.publish(message);
        }
    }

    ros::NodeHandle node_;
    ros::NodeHandle private_node_;
    ros::Publisher publisher_;
    ros::Subscriber primary_sub_;
    ros::Subscriber fallback_sub_;
    std::string primary_topic_;
    std::string fallback_topic_;
    std::string output_topic_;
    double timeout_sec_ = 0.2;
    bool have_primary_ = false;
    ros::Time last_primary_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "imu_mux");
    ImuMuxNode node;
    ros::spin();
    return 0;
}

#endif
