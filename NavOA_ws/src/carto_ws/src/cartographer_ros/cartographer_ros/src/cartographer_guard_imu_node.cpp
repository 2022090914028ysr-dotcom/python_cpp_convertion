#include <cmath>
#include <csignal>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <cartographer_ros_msgs/StartTrajectory.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>

#include "guard_process_controller.h"

namespace {

constexpr int kIdle = 0;
constexpr int kFallen = 1;
constexpr int kRecovering = 2;
const char* kHardReset = "hard_reset";
const char* kSeeded = "seeded_hard_restart";

std::string n0(double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.0f", value);
  return buf;
}

std::string n1(double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f", value);
  return buf;
}

std::string n2(double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", value);
  return buf;
}

void sleep_sec(double seconds) {
  const ros::Time end = ros::Time::now() + ros::Duration(seconds);
  while (ros::ok() && ros::Time::now() < end) {
    ros::spinOnce();
    ros::WallDuration(0.01).sleep();
  }
}

void rpy_deg(const geometry_msgs::Quaternion& q, double& roll_deg, double& pitch_deg) {
  tf2::Quaternion quat(q.x, q.y, q.z, q.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
  roll_deg = std::abs(roll * 180.0 / M_PI);
  pitch_deg = std::abs(pitch * 180.0 / M_PI);
}

class CartographerImuGuard {
 public:
  CartographerImuGuard() : pnh_("~"), tf_buffer_(), tf_listener_(tf_buffer_) {
    pnh_.param("imu_topic", imu_topic_, std::string("/imu_mux"));
    pnh_.param("fall_roll_threshold_deg", fall_roll_threshold_deg_, 20.0);
    pnh_.param("fall_pitch_threshold_deg", fall_pitch_threshold_deg_, 30.0);
    pnh_.param("upright_roll_threshold_deg", upright_roll_threshold_deg_, 5.0);
    pnh_.param("upright_pitch_threshold_deg", upright_pitch_threshold_deg_, 5.0);
    pnh_.param("upright_confirm_frames", upright_confirm_frames_, 5);
    pnh_.param("min_pending_duration", min_pending_duration_, 1.5);
    pnh_.param("reset_cooldown", reset_cooldown_, 10.0);
    pnh_.param("cartographer_node_name", cartographer_node_name_, std::string("/cartographer_node"));
    pnh_.param("cartographer_grid_node_name", cartographer_grid_node_name_,
               std::string("/cartographer_occupancy_grid_node"));
    pnh_.param("reset_launch_package", reset_launch_package_, std::string("cartographer_ros"));
    pnh_.param("reset_launch_file", reset_launch_file_,
               std::string("cartographer_localization_runtime.launch"));
    pnh_.param("config_dir", config_dir_, std::string());
    pnh_.param("config_file", config_file_, std::string());
    pnh_.param("load_state_filename", load_state_filename_, std::string());
    pnh_.param("recovery_mode", recovery_mode_, std::string(kHardReset));
    pnh_.param("map_frame", map_frame_, std::string("map"));
    pnh_.param("robot_frame", robot_frame_, std::string("base_link"));
    pnh_.param("start_service", start_service_, std::string("/start_trajectory"));
    pnh_.param("seed_pose_max_age", seed_pose_max_age_, 30.0);
    pnh_.param("seed_start_timeout", seed_start_timeout_, 20.0);
    std::string backend = "system";
    pnh_.param("process_backend", backend, std::string("system"));
    if (backend == "fake") {
      std::string trace;
      bool launch_fail = false;
      bool child_exit = false;
      pnh_.param("process_trace", trace, std::string("/tmp/guard_process_trace"));
      pnh_.param("fake_launch_fail", launch_fail, false);
      pnh_.param("fake_child_exit", child_exit, false);
      process_.reset(new guard_process::FakeProcessController(trace, launch_fail, child_exit));
    } else {
      process_.reset(new guard_process::SystemProcessController());
    }
    timer_ = nh_.createTimer(ros::Duration(0.5), &CartographerImuGuard::pose_cache_callback, this);
    imu_sub_ = nh_.subscribe(imu_topic_, 20, &CartographerImuGuard::imu_callback, this);
    ROS_INFO("CartographerImuGuard: fall detect |roll|>%sdeg or |pitch|>%sdeg. Recovery mode: %s.",
             n0(fall_roll_threshold_deg_).c_str(), n0(fall_pitch_threshold_deg_).c_str(),
             recovery_mode_.c_str());
  }

 private:
  void kill_node_if_running(const std::string& node_name) {
    try {
      process_->kill_node(node_name);
    } catch (const std::exception& exc) {
      ROS_WARN("Failed to kill %s: %s", node_name.c_str(), exc.what());
    }
  }

  void pose_cache_callback(const ros::TimerEvent&) {
    if (recovery_mode_ != kSeeded || state_ != kIdle) {
      return;
    }
    try {
      const auto trans =
          tf_buffer_.lookupTransform(map_frame_, robot_frame_, ros::Time(0), ros::Duration(0.05));
      tf2::Quaternion quat(trans.transform.rotation.x, trans.transform.rotation.y,
                           trans.transform.rotation.z, trans.transform.rotation.w);
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
      cached_valid_ = true;
      cached_time_ = ros::Time::now().toSec();
      cached_x_ = trans.transform.translation.x;
      cached_y_ = trans.transform.translation.y;
      cached_yaw_ = yaw;
    } catch (const tf2::TransformException&) {
    }
  }

  void stop_cartographer_nodes() {
    kill_node_if_running(cartographer_grid_node_name_);
    kill_node_if_running(cartographer_node_name_);
    sleep_sec(1.0);
    cartographer_stopped_ = true;
  }

  void start_seeded_trajectory() {
    if (!cached_valid_) {
      throw std::runtime_error("no cached pose available");
    }
    const double pose_age = ros::Time::now().toSec() - cached_time_;
    if (pose_age > seed_pose_max_age_) {
      throw std::runtime_error("cached pose too old: " + n1(pose_age) + "s");
    }
    if (!ros::service::waitForService(start_service_, ros::Duration(seed_start_timeout_))) {
      throw std::runtime_error("timeout exceeded while waiting for service " + start_service_);
    }
    cartographer_ros_msgs::StartTrajectory req;
    req.request.configuration_directory = config_dir_;
    req.request.configuration_basename = config_file_;
    req.request.use_initial_pose = true;
    req.request.relative_to_trajectory_id = 0;
    req.request.initial_pose.position.x = cached_x_;
    req.request.initial_pose.position.y = cached_y_;
    req.request.initial_pose.position.z = 0.0;
    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, cached_yaw_);
    req.request.initial_pose.orientation.x = quat.x();
    req.request.initial_pose.orientation.y = quat.y();
    req.request.initial_pose.orientation.z = quat.z();
    req.request.initial_pose.orientation.w = quat.w();
    if (!ros::service::call(start_service_, req)) {
      throw std::runtime_error("start_trajectory failed: service call failed");
    }
    if (req.response.status.code != 0) {
      throw std::runtime_error("start_trajectory failed: " + req.response.status.message);
    }
    ROS_WARN("IMU SEEDED RESTART: trajectory_id=%d, pose_age=%ss, x=%s, y=%s, yaw=%sdeg",
             req.response.trajectory_id, n1(pose_age).c_str(), n2(cached_x_).c_str(),
             n2(cached_y_).c_str(), n1(cached_yaw_ * 180.0 / M_PI).c_str());
  }

  std::vector<std::string> launch_cmd(bool seeded) const {
    std::vector<std::string> cmd = {
        "roslaunch",
        reset_launch_package_,
        reset_launch_file_,
        "configuration_directory:=" + config_dir_,
        "configuration_basename:=" + config_file_,
        "load_state_filename:=" + load_state_filename_,
        "launch_rviz:=false",
    };
    if (seeded) {
      cmd.push_back("start_trajectory_with_default_topics:=false");
    }
    return cmd;
  }

  static std::string join(const std::vector<std::string>& cmd) {
    std::ostringstream out;
    for (size_t i = 0; i < cmd.size(); ++i) {
      if (i != 0) {
        out << " ";
      }
      out << cmd[i];
    }
    return out.str();
  }

  void terminate_previous() {
    if (launch_pid_ > 0 && process_->is_running(launch_pid_)) {
      try {
        process_->terminate_group(launch_pid_);
      } catch (const std::exception&) {
      }
    }
  }

  void hard_reset_cartographer(const std::string& reason) {
    hard_resetting_ = true;
    last_reset_time_ = ros::Time::now().toSec();
    ROS_WARN("IMU HARD RESET: %s", reason.c_str());
    terminate_previous();
    stop_cartographer_nodes();
    const auto cmd = launch_cmd(false);
    ROS_WARN("IMU HARD RESET: relaunch: %s", join(cmd).c_str());
    launch_pid_ = process_->launch(cmd);
    cartographer_stopped_ = false;
    hard_resetting_ = false;
    state_ = kIdle;
    ROS_WARN("IMU HARD RESET: relaunch started.");
  }

  void seeded_restart_cartographer(const std::string& reason) {
    hard_resetting_ = true;
    last_reset_time_ = ros::Time::now().toSec();
    ROS_WARN("IMU SEEDED HARD RESTART: %s", reason.c_str());
    terminate_previous();
    const auto cmd = launch_cmd(true);
    ROS_WARN("IMU SEEDED HARD RESTART: relaunch: %s", join(cmd).c_str());
    launch_pid_ = process_->launch(cmd);
    try {
      start_seeded_trajectory();
      cartographer_stopped_ = false;
      hard_resetting_ = false;
      state_ = kIdle;
    } catch (const std::exception& exc) {
      ROS_ERROR("Seeded restart failed: %s. Falling back to hard reset.", exc.what());
      cartographer_stopped_ = false;
      hard_resetting_ = false;
      hard_reset_cartographer("seeded restart fallback after " + reason);
    }
  }

  void imu_callback(const sensor_msgs::Imu::ConstPtr& msg) {
    try {
      handle_imu(*msg);
    } catch (const std::exception& exc) {
      ROS_ERROR("bad callback: %s", exc.what());
    }
  }

  void handle_imu(const sensor_msgs::Imu& msg) {
    if (hard_resetting_ || state_ == kRecovering) {
      return;
    }
    const double now = ros::Time::now().toSec();
    if (now - last_reset_time_ < reset_cooldown_) {
      ROS_INFO_THROTTLE(2.0, "IMU COOLDOWN: %ss remaining",
                        n1(reset_cooldown_ - (now - last_reset_time_)).c_str());
      return;
    }
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    rpy_deg(msg.orientation, roll_deg, pitch_deg);
    if (state_ == kFallen) {
      const double pending_elapsed = now - pending_reset_since_;
      if (roll_deg <= upright_roll_threshold_deg_ && pitch_deg <= upright_pitch_threshold_deg_) {
        upright_confirm_count_ += 1;
      } else {
        upright_confirm_count_ = 0;
      }
      if (pending_elapsed >= min_pending_duration_ &&
          upright_confirm_count_ >= upright_confirm_frames_) {
        const std::string reason = pending_reset_reason_;
        pending_reset_reason_.clear();
        pending_reset_since_ = 0.0;
        upright_confirm_count_ = 0;
        state_ = kRecovering;
        ROS_WARN("IMU UPRIGHT CONFIRMED: |roll|=%sdeg, |pitch|=%sdeg after %ss. Triggering recovery.",
                 n1(roll_deg).c_str(), n1(pitch_deg).c_str(), n1(pending_elapsed).c_str());
        if (recovery_mode_ == kSeeded) {
          seeded_restart_cartographer(reason);
        } else {
          hard_reset_cartographer(reason);
        }
      } else {
        ROS_INFO_THROTTLE(2.0,
                          "IMU WAITING UPRIGHT: |roll|=%s/%sdeg, |pitch|=%s/%sdeg, frames=%d/%d, "
                          "elapsed=%s/%ss",
                          n1(roll_deg).c_str(), n1(upright_roll_threshold_deg_).c_str(),
                          n1(pitch_deg).c_str(), n1(upright_pitch_threshold_deg_).c_str(),
                          upright_confirm_count_, upright_confirm_frames_, n1(pending_elapsed).c_str(),
                          n1(min_pending_duration_).c_str());
      }
      return;
    }
    if (roll_deg > fall_roll_threshold_deg_ || pitch_deg > fall_pitch_threshold_deg_) {
      pending_reset_reason_ = "fall: |roll|=" + n1(roll_deg) + "deg, |pitch|=" + n1(pitch_deg) + "deg";
      pending_reset_since_ = now;
      upright_confirm_count_ = 0;
      state_ = kFallen;
      ROS_WARN("IMU FALL DETECTED: |roll|=%sdeg (thr=%s), |pitch|=%sdeg (thr=%s). Waiting for upright.",
               n1(roll_deg).c_str(), n0(fall_roll_threshold_deg_).c_str(), n1(pitch_deg).c_str(),
               n0(fall_pitch_threshold_deg_).c_str());
      if (recovery_mode_ == kSeeded) {
        ROS_WARN("IMU SEEDED HARD RESTART: stopping Cartographer while fallen.");
        stop_cartographer_nodes();
      }
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  ros::Subscriber imu_sub_;
  ros::Timer timer_;
  std::unique_ptr<guard_process::ProcessController> process_;
  std::string imu_topic_;
  double fall_roll_threshold_deg_ = 20.0;
  double fall_pitch_threshold_deg_ = 30.0;
  double upright_roll_threshold_deg_ = 5.0;
  double upright_pitch_threshold_deg_ = 5.0;
  int upright_confirm_frames_ = 5;
  double min_pending_duration_ = 1.5;
  double reset_cooldown_ = 10.0;
  std::string cartographer_node_name_;
  std::string cartographer_grid_node_name_;
  std::string reset_launch_package_;
  std::string reset_launch_file_;
  std::string config_dir_;
  std::string config_file_;
  std::string load_state_filename_;
  std::string recovery_mode_;
  std::string map_frame_;
  std::string robot_frame_;
  std::string start_service_;
  double seed_pose_max_age_ = 30.0;
  double seed_start_timeout_ = 20.0;
  int state_ = kIdle;
  double last_reset_time_ = 0.0;
  int launch_pid_ = 0;
  bool hard_resetting_ = false;
  bool cartographer_stopped_ = false;
  std::string pending_reset_reason_;
  double pending_reset_since_ = 0.0;
  int upright_confirm_count_ = 0;
  bool cached_valid_ = false;
  double cached_time_ = 0.0;
  double cached_x_ = 0.0;
  double cached_y_ = 0.0;
  double cached_yaw_ = 0.0;
};

}  // namespace

void on_term(int) { ros::shutdown(); }

int main(int argc, char** argv) {
  ros::init(argc, argv, "cartographer_guard_imu");
  std::signal(SIGTERM, on_term);
  CartographerImuGuard node;
  ros::spin();
  return 0;
}
