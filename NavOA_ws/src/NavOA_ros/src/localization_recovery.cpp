#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>

namespace {

double quaternion_to_yaw(const geometry_msgs::Quaternion& quat) {
  tf2::Quaternion q(quat.x, quat.y, quat.z, quat.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;
}

double normalize_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

class LocalizationRecoveryNode {
 public:
  explicit LocalizationRecoveryNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
      : tf_buffer_(), tf_listener_(tf_buffer_) {
    pnh.param("position_jump_threshold", position_jump_threshold_, 1.0);
    pnh.param("rotation_jump_threshold", rotation_jump_threshold_, 1.0);
    pnh.param("imu_accel_spike_threshold", imu_accel_spike_threshold_, 15.0);
    pnh.param("imu_delta_accel_threshold", imu_delta_accel_threshold_, 7.0);
    pnh.param("odom_inconsistency_threshold", odom_inconsistency_threshold_, 1.5);
    pnh.param("scan_timeout", scan_timeout_, 2.0);
    pnh.param("trigger_cooldown", trigger_cooldown_, 30.0);
    pnh.param("recovery_hold", recovery_hold_, 20.0);

    pnh.param("localization_mode", localization_mode_, std::string("slam_toolbox"));
    pnh.param("global_localization_service", global_localization_service_,
              std::string("/global_localization"));
    pnh.param("slam_toolbox_node_name", slam_toolbox_node_name_, std::string("slam_toolbox"));
    pnh.param("slam_toolbox_reset_service", slam_toolbox_reset_service_,
              std::string("/" + slam_toolbox_node_name_ + "/reset"));
    pnh.param("cartographer_reset_service", cartographer_reset_service_,
              std::string("/cartographer_reset"));
    pnh.param("initialpose_topic", initialpose_topic_, std::string("/initialpose"));
    pnh.param("base_frame", base_frame_, std::string("base_link"));
    pnh.param("publish_initialpose", publish_initialpose_, true);
    pnh.param("stop_robot_on_relocalization", stop_robot_on_relocalization_, false);
    pnh.param("cmd_vel_topic", cmd_vel_topic_, std::string("/cmd_vel"));

    odom_sub_ = nh.subscribe("/odometry/filtered", 5, &LocalizationRecoveryNode::odom_callback, this);
    imu_sub_ = nh.subscribe("/imu/data", 10, &LocalizationRecoveryNode::imu_callback, this);
    scan_sub_ = nh.subscribe("/scan", 1, &LocalizationRecoveryNode::scan_callback, this);
    status_pub_ = nh.advertise<std_msgs::String>("/localization_status", 1, true);
    initialpose_pub_ =
        nh.advertise<geometry_msgs::PoseWithCovarianceStamped>(initialpose_topic_, 1);
    if (stop_robot_on_relocalization_) {
      cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 1);
    }
    trigger_service_ =
        nh.advertiseService("/relocalization_trigger", &LocalizationRecoveryNode::on_manual_trigger, this);

    last_scan_time_ = ros::Time::now();
    last_trigger_time_ = ros::Time(0);
    publish_status(localization_status_);
    timer_ = nh.createTimer(ros::Duration(0.5), &LocalizationRecoveryNode::timer_callback, this);
    ROS_INFO("LocalizationRecoveryNode initialized in %s mode", localization_mode_.c_str());
  }

 private:
  void odom_callback(const nav_msgs::Odometry::ConstPtr& msg) {
    if (!prev_odom_) {
      prev_odom_ = msg;
      return;
    }
    const double dt = (msg->header.stamp - prev_odom_->header.stamp).toSec();
    if (dt <= 0.0 || dt > 5.0) {
      prev_odom_ = msg;
      return;
    }
    const double dx = msg->pose.pose.position.x - prev_odom_->pose.pose.position.x;
    const double dy = msg->pose.pose.position.y - prev_odom_->pose.pose.position.y;
    const double dist = std::hypot(dx, dy);
    const double yaw = quaternion_to_yaw(msg->pose.pose.orientation);
    const double prev_yaw = quaternion_to_yaw(prev_odom_->pose.pose.orientation);
    const double yaw_delta = normalize_angle(yaw - prev_yaw);
    if (dist > position_jump_threshold_ || std::fabs(yaw_delta) > rotation_jump_threshold_) {
      report_abnormal("pose jump: dist=" + format_fixed(dist, 2) + "m, yaw=" + format_fixed(yaw_delta, 2) +
                      "rad");
    }
    const double odom_speed =
        std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    const double measured_speed = dist / dt;
    if (std::fabs(measured_speed - odom_speed) > odom_inconsistency_threshold_) {
      report_abnormal("odometry inconsistency: measured=" + format_fixed(measured_speed, 2) +
                      "m/s, reported=" + format_fixed(odom_speed, 2) + "m/s");
    }
    prev_odom_ = msg;
  }

  void imu_callback(const sensor_msgs::Imu::ConstPtr& msg) {
    if (!prev_imu_) {
      prev_imu_ = msg;
      return;
    }
    const double ax = msg->linear_acceleration.x;
    const double ay = msg->linear_acceleration.y;
    const double az = msg->linear_acceleration.z;
    const auto& prev = prev_imu_->linear_acceleration;
    const double da = std::sqrt((ax - prev.x) * (ax - prev.x) + (ay - prev.y) * (ay - prev.y) +
                                (az - prev.z) * (az - prev.z));
    const double acc_norm = std::sqrt(ax * ax + ay * ay + az * az);
    if (da > imu_delta_accel_threshold_ || acc_norm > imu_accel_spike_threshold_) {
      report_abnormal("IMU spike: delta=" + format_fixed(da, 2) + "m/s^2, norm=" + format_fixed(acc_norm, 2) +
                      "m/s^2");
    }
    prev_imu_ = msg;
  }

  void scan_callback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    last_scan_time_ = (msg->header.stamp != ros::Time(0)) ? msg->header.stamp : ros::Time::now();
  }

  bool on_manual_trigger(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    ROS_INFO("Manual relocalization trigger requested");
    trigger_relocalization("manual request");
    res.success = true;
    res.message = "Relocalization triggered";
    return true;
  }

  void report_abnormal(const std::string& reason) {
    const ros::Time now = ros::Time::now();
    if ((now - last_trigger_time_).toSec() < trigger_cooldown_) {
      ROS_WARN("Abnormal condition detected but still in cooldown: %s", reason.c_str());
      return;
    }
    ROS_WARN("Abnormal localization condition detected: %s", reason.c_str());
    localization_status_ = "LOST";
    publish_status(localization_status_);
    trigger_relocalization(reason);
  }

  void trigger_relocalization(const std::string&) {
    last_trigger_time_ = ros::Time::now();
    recovery_active_ = true;
    localization_status_ = "RECOVERING";
    publish_status(localization_status_);
    publish_recovery_halt();
    if (localization_mode_ == "amcl") {
      call_amcl_global_localization();
    } else if (localization_mode_ == "slam_toolbox") {
      perform_slam_toolbox_relocalization();
    } else if (localization_mode_ == "cartographer") {
      perform_cartographer_relocalization();
    } else {
      ROS_WARN("Unknown localization_mode=%s, skipping automatic recovery", localization_mode_.c_str());
    }
  }

  void call_amcl_global_localization() {
    try {
      if (!ros::service::waitForService(global_localization_service_, ros::Duration(2.0))) {
        throw std::runtime_error("timeout exceeded while waiting for service " +
                                 global_localization_service_);
      }
      std_srvs::Trigger srv;
      if (!ros::service::call(global_localization_service_, srv)) {
        throw std::runtime_error("service [" + global_localization_service_ + "] unavailable");
      }
      ROS_INFO("AMCL global localization service returned: success=%s, message=%s",
               srv.response.success ? "True" : "False", srv.response.message.c_str());
    } catch (const std::exception& ex) {
      ROS_WARN("Failed to call AMCL global localization service %s: %s",
               global_localization_service_.c_str(), ex.what());
    }
    publish_initial_pose_guess();
  }

  void perform_slam_toolbox_relocalization() {
    publish_initial_pose_guess();
    bool reset_success = false;
    if (!slam_toolbox_reset_service_.empty()) {
      try {
        if (!ros::service::waitForService(slam_toolbox_reset_service_, ros::Duration(2.0))) {
          throw std::runtime_error("timeout exceeded while waiting for service " +
                                   slam_toolbox_reset_service_);
        }
        std_srvs::Trigger srv;
        if (!ros::service::call(slam_toolbox_reset_service_, srv)) {
          throw std::runtime_error("service [" + slam_toolbox_reset_service_ + "] unavailable");
        }
        reset_success = srv.response.success;
        ROS_INFO("Slam Toolbox reset service returned: success=%s, message=%s",
                 srv.response.success ? "True" : "False", srv.response.message.c_str());
      } catch (const std::exception& ex) {
        ROS_WARN("Slam Toolbox reset service not available: %s", ex.what());
      }
    }
    if (!reset_success) {
      ROS_INFO("Published initialpose to help SLAM Toolbox relocalize");
    }
  }

  void perform_cartographer_relocalization() {
    publish_initial_pose_guess();
    if (!cartographer_reset_service_.empty()) {
      try {
        if (!ros::service::waitForService(cartographer_reset_service_, ros::Duration(2.0))) {
          throw std::runtime_error("timeout exceeded while waiting for service " +
                                   cartographer_reset_service_);
        }
        std_srvs::Trigger srv;
        if (!ros::service::call(cartographer_reset_service_, srv)) {
          throw std::runtime_error("service [" + cartographer_reset_service_ + "] unavailable");
        }
        ROS_INFO("Cartographer reset service returned: success=%s, message=%s",
                 srv.response.success ? "True" : "False", srv.response.message.c_str());
        if (!srv.response.success) {
          ROS_WARN("Cartographer relocalization failed to restart Cartographer: %s",
                   srv.response.message.c_str());
          localization_status_ = "LOST";
          publish_status(localization_status_);
        }
      } catch (const std::exception& ex) {
        ROS_WARN("Cartographer reset service not available: %s", ex.what());
        localization_status_ = "LOST";
        publish_status(localization_status_);
      }
    } else {
      ROS_INFO("Published initialpose for Cartographer relocalization");
    }
  }

  void publish_initial_pose_guess() {
    if (!publish_initialpose_) {
      return;
    }
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = "map";
    pose.pose.pose = get_map_pose_guess();
    pose.pose.covariance[0] = 0.5;
    pose.pose.covariance[7] = 0.5;
    pose.pose.covariance[35] = 0.8;
    initialpose_pub_.publish(pose);
    ROS_INFO("Published initialpose guess for relocalization");
  }

  geometry_msgs::Pose get_map_pose_guess() {
    geometry_msgs::Pose pose;
    try {
      const geometry_msgs::TransformStamped tf =
          tf_buffer_.lookupTransform("map", base_frame_, ros::Time(0), ros::Duration(0.5));
      pose.position.x = tf.transform.translation.x;
      pose.position.y = tf.transform.translation.y;
      pose.position.z = tf.transform.translation.z;
      pose.orientation = tf.transform.rotation;
      ROS_DEBUG("Using tf map->%s pose as relocalization seed", base_frame_.c_str());
    } catch (const tf2::TransformException&) {
      ROS_WARN("Unable to get map->%s transform for pose guess; using zero pose", base_frame_.c_str());
      pose.orientation.w = 1.0;
    }
    return pose;
  }

  void publish_recovery_halt() {
    if (stop_robot_on_relocalization_ && cmd_vel_pub_) {
      cmd_vel_pub_.publish(geometry_msgs::Twist());
      ROS_INFO("Published zero cmd_vel while relocalization is active");
    }
  }

  void timer_callback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    if (recovery_active_) {
      publish_recovery_halt();
      if ((now - last_trigger_time_).toSec() >= recovery_hold_) {
        recovery_active_ = false;
        localization_status_ = "OK";
        publish_status(localization_status_);
        ROS_INFO("Localization recovery hold complete, setting status OK");
        return;
      }
    }
    if ((now - last_scan_time_).toSec() > scan_timeout_ && localization_status_ != "LOST") {
      localization_status_ = "LOST";
      publish_status(localization_status_);
      ROS_WARN("No /scan message received for %.1fs, marking localization status LOST",
               (now - last_scan_time_).toSec());
    }
  }

  void publish_status(const std::string& status) {
    std_msgs::String msg;
    msg.data = status;
    status_pub_.publish(msg);
  }

  static std::string format_fixed(double value, int digits) {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(digits);
    out << value;
    return out.str();
  }

  double position_jump_threshold_ = 1.0;
  double rotation_jump_threshold_ = 1.0;
  double imu_accel_spike_threshold_ = 15.0;
  double imu_delta_accel_threshold_ = 7.0;
  double odom_inconsistency_threshold_ = 1.5;
  double scan_timeout_ = 2.0;
  double trigger_cooldown_ = 30.0;
  double recovery_hold_ = 20.0;
  std::string localization_mode_;
  std::string global_localization_service_;
  std::string slam_toolbox_node_name_;
  std::string slam_toolbox_reset_service_;
  std::string cartographer_reset_service_;
  std::string initialpose_topic_;
  std::string base_frame_;
  bool publish_initialpose_ = true;
  bool stop_robot_on_relocalization_ = false;
  std::string cmd_vel_topic_;

  ros::Subscriber odom_sub_;
  ros::Subscriber imu_sub_;
  ros::Subscriber scan_sub_;
  ros::Publisher status_pub_;
  ros::Publisher initialpose_pub_;
  ros::Publisher cmd_vel_pub_;
  ros::ServiceServer trigger_service_;
  ros::Timer timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  nav_msgs::Odometry::ConstPtr prev_odom_;
  sensor_msgs::Imu::ConstPtr prev_imu_;
  ros::Time last_scan_time_;
  ros::Time last_trigger_time_;
  bool recovery_active_ = false;
  std::string localization_status_ = "OK";
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "localization_recovery");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  try {
    LocalizationRecoveryNode node(nh, pnh);
    ros::spin();
  } catch (const ros::Exception&) {
  }
  return 0;
}
