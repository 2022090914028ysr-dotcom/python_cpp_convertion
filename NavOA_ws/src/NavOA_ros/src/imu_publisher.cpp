// WIT IMU publisher. Finite frames match scripts/imu_publisher.py and
// scripts/imu_controller.py. Open failure does not publish simulated data.

#include "imu_device.hpp"

#include <sensor_msgs/Imu.h>
#include <ros/ros.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

namespace {

double wall_now() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void fill_covariance(boost::array<double, 9>& field, double diagonal) {
    field.fill(0.0);
    field[0] = diagonal;
    field[4] = diagonal;
    field[8] = diagonal;
}

imu::Sample simulated_sample(double now_sec) {
    imu::Sample sample;
    sample.roll = std::sin(now_sec * 0.5) * 0.02;
    sample.pitch = std::cos(now_sec * 0.3) * 0.01;
    sample.yaw = std::sin(now_sec * 0.1) * 0.005;
    sample.gyro_x = sample.roll * 0.1;
    sample.gyro_y = sample.pitch * 0.1;
    sample.gyro_z = sample.yaw * 0.1;
    sample.sample_time_sec = now_sec;
    sample.valid = true;
    return sample;
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "imu_publisher");
    ros::NodeHandle node;
    ros::NodeHandle private_node("~");

    std::string topic = "/imu";
    std::string frame_id = "imu_link";
    std::string port = "/dev/ttys*";
    int baudrate = 230400;
    double rate_hz = 200.0;
    bool simulate = false;
    private_node.param("imu_topic", topic, topic);
    private_node.param("frame_id", frame_id, frame_id);
    private_node.param("serial_port", port, port);
    private_node.param("baudrate", baudrate, baudrate);
    private_node.param("rate", rate_hz, rate_hz);
    private_node.param("simulate", simulate, false);

    imu::ImuDevice device;
    if (!simulate) {
        const char* guard = std::getenv("IMU_FORBID_REAL");
        if (guard != nullptr && guard[0] == '1' && imu::forbidden_device(port)) {
            ROS_FATAL("Refusing real serial device %s while IMU_FORBID_REAL=1", port.c_str());
            return 2;
        }
        const imu::DeviceResult opened = device.open_port(port, baudrate);
        if (opened.status != imu::DeviceStatus::Ok) {
            ROS_ERROR("IMU serial open failed: %s", opened.detail.c_str());
            ROS_ERROR("IMU staying in error state; simulated data is not published");
            return 1;
        }
        ROS_INFO("IMU serial opened: %s %d 8N1", port.c_str(), baudrate);
    } else {
        ROS_WARN("Explicit IMU simulation enabled; the serial port is not opened");
    }

    ros::Publisher publisher = node.advertise<sensor_msgs::Imu>(topic, 10);
    ROS_INFO("imu_publisher topic=%s frame_id=%s rate=%.1f", topic.c_str(), frame_id.c_str(), rate_hz);

    std::atomic<bool> running{true};
    std::thread reader([&] {
        while (running) {
            if (simulate) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const imu::DeviceResult result = device.read_once(wall_now());
            if (result.status == imu::DeviceStatus::WriteFailed ||
                result.status == imu::DeviceStatus::ReadFailed) {
                ROS_ERROR("IMU serial error: %s", result.detail.c_str());
            }
            if (result.repeated_failure) {
                ROS_WARN("IMU consecutive read failures: 10");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    const ros::Time warmup_end = ros::Time::now() + ros::Duration(1.0);
    while (ros::ok() && ros::Time::now() < warmup_end) {
        ros::spinOnce();
        ros::Duration(0.01).sleep();
    }

    ros::Rate rate(rate_hz > 0.0 ? rate_hz : 200.0);
    while (ros::ok()) {
        const double now = wall_now();
        const imu::Sample sample = simulate ? simulated_sample(now) : device.latest();
        if (imu::is_fresh(sample, now)) {
            sensor_msgs::Imu message;
            message.header.stamp = ros::Time::now();
            message.header.frame_id = frame_id;
            message.linear_acceleration.x = sample.accel_x;
            message.linear_acceleration.y = sample.accel_y;
            message.linear_acceleration.z = sample.accel_z;
            message.angular_velocity.x = sample.gyro_x;
            message.angular_velocity.y = sample.gyro_y;
            message.angular_velocity.z = sample.gyro_z;
            const imu::Quaternion orientation =
                imu::euler_to_quaternion(sample.roll, sample.pitch, sample.yaw);
            message.orientation.x = orientation.x;
            message.orientation.y = orientation.y;
            message.orientation.z = orientation.z;
            message.orientation.w = orientation.w;
            fill_covariance(message.angular_velocity_covariance, 1e-4);
            fill_covariance(message.linear_acceleration_covariance, 1e-3);
            fill_covariance(message.orientation_covariance, 1e-4);
            publisher.publish(message);
        } else {
            ROS_WARN_THROTTLE(2.0, "waiting for a fresh IMU sample");
        }
        ros::spinOnce();
        rate.sleep();
    }

    running = false;
    reader.join();
    device.close_port();
    if (simulate) {
        std::cerr << "IMU simulation stopped\n";
    } else {
        std::cerr << "IMU serial closed\n";
    }
    return 0;
}
