// Behavior matches scripts/send_forward_goal.py.
// The goal topic is fixed at /move_base_simple/goal. Tests must remap it.
// turn_distance is read only after the base transform lookup succeeds.

#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <string>

int main(int argc, char** argv) {
    ros::init(argc, argv, "send_forward_goal");
    ros::NodeHandle private_nh("~");
    ros::NodeHandle nh;

    std::string target_frame = "map";
    std::string base_frame = "base_link";
    double distance = 10.0;
    double z = 0.0;
    double yaw_offset = 0.0;
    std::string mode = "face_goal";
    private_nh.param("target_frame", target_frame, target_frame);
    private_nh.param("base_frame", base_frame, base_frame);
    private_nh.param("distance", distance, distance);
    private_nh.param("z", z, z);
    private_nh.param("yaw_offset", yaw_offset, yaw_offset);
    private_nh.param("mode", mode, mode);

    ros::Publisher pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 1, true);
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);

    geometry_msgs::TransformStamped transform;
    try {
        transform = tf_buffer.lookupTransform(target_frame, base_frame, ros::Time(0), ros::Duration(5.0));
    } catch (const tf2::TransformException& error) {
        ROS_ERROR("TF lookup failed %s -> %s: %s", target_frame.c_str(), base_frame.c_str(), error.what());
        return 0;
    }

    double turn_distance = 1.0;
    private_nh.param("turn_distance", turn_distance, turn_distance);

    geometry_msgs::PointStamped point;
    point.header.stamp = ros::Time::now();
    point.header.frame_id = base_frame;
    if (mode == "turn_left") {
        point.point.x = 0.0;
        point.point.y = turn_distance;
    } else if (mode == "turn_right") {
        point.point.x = 0.0;
        point.point.y = -turn_distance;
    } else {
        point.point.x = distance;
        point.point.y = 0.0;
    }
    point.point.z = z;

    geometry_msgs::PointStamped transformed;
    try {
        tf2::doTransform(point, transformed, transform);
    } catch (const std::exception& error) {
        ROS_ERROR("Point transform failed: %s", error.what());
        return 0;
    }

    geometry_msgs::PoseStamped goal;
    goal.header.stamp = ros::Time::now();
    goal.header.frame_id = target_frame;
    goal.pose.position = transformed.point;

    const tf2::Quaternion base_rotation(
        transform.transform.rotation.x, transform.transform.rotation.y,
        transform.transform.rotation.z, transform.transform.rotation.w);
    tf2::Matrix3x3 base_matrix(base_rotation);
    double roll = 0.0;
    double pitch = 0.0;
    double base_yaw = 0.0;
    base_matrix.getRPY(roll, pitch, base_yaw);

    double yaw = 0.0;
    const double base_x = transform.transform.translation.x;
    const double base_y = transform.transform.translation.y;
    if (mode == "face_goal") {
        yaw = std::atan2(transformed.point.y - base_y, transformed.point.x - base_x);
    } else if (mode == "turn_left") {
        yaw = base_yaw + M_PI / 2.0;
    } else if (mode == "turn_right") {
        yaw = base_yaw - M_PI / 2.0;
    } else if (mode == "keep_current") {
        yaw = base_yaw;
    } else {
        ROS_WARN("Unknown mode %s, fallback to face_goal", mode.c_str());
        yaw = std::atan2(transformed.point.y - base_y, transformed.point.x - base_x);
    }
    yaw += yaw_offset;

    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, yaw);
    goal.pose.orientation.x = orientation.x();
    goal.pose.orientation.y = orientation.y();
    goal.pose.orientation.z = orientation.z();
    goal.pose.orientation.w = orientation.w();

    ROS_INFO("Publishing 2D Nav Goal: distance %.2fm, frame=%s", distance, target_frame.c_str());
    pub.publish(goal);
    ros::Duration(0.5).sleep();
    return 0;
}
