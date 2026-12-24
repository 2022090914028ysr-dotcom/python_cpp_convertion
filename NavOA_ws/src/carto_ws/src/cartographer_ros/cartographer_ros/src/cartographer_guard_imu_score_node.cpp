#include <cmath>
#include <csignal>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Float32.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>

#include "guard_process_controller.h"

namespace {

constexpr int kIdle = 0;
constexpr int kFallen = 1;
constexpr int kRecovering = 2;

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

std::string n3(double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", value);
  return buf;
}

void sleep_sec(double seconds) {
  const ros::Time end = ros::Time::now() + ros::Duration(seconds);
  while (ros::ok() && ros::Time::now() < end) {
    ros::spinOnce();
    ros::WallDuration(0.01).sleep();
  }
}

void rpy(const geometry_msgs::Quaternion& q, double& roll, double& pitch, double& yaw) {
  tf2::Quaternion quat(q.x, q.y, q.z, q.w);
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
}

class CartographerImuScoreGuard {
 public:
  CartographerImuScoreGuard() : pnh_("~") {
    pnh_.param("imu_enabled", imu_enabled_, true);
    pnh_.param("imu_topic", imu_topic_, std::string("/imu_serial"));
    pnh_.param("fall_roll_threshold_deg", fall_roll_threshold_deg_, 20.0);
    pnh_.param("fall_pitch_threshold_deg", fall_pitch_threshold_deg_, 30.0);
    pnh_.param("upright_roll_threshold_deg", upright_roll_threshold_deg_, 5.0);
    pnh_.param("upright_pitch_threshold_deg", upright_pitch_threshold_deg_, 10.0);
    pnh_.param("upright_confirm_frames", upright_confirm_frames_, 5);
    pnh_.param("min_pending_duration", min_pending_duration_, 1.5);
    pnh_.param("score_enabled", score_enabled_, true);
    pnh_.param("score_topic", score_topic_, std::string("/matching_score"));
    pnh_.param("score_threshold", score_threshold_, 0.60);
    pnh_.param("score_consecutive_frames", score_consecutive_frames_, 10);
    pnh_.param("offset_enabled", offset_enabled_, true);
    pnh_.param("offset_threshold", offset_threshold_, 0.50);
    pnh_.param("offset_consecutive_frames", offset_consecutive_frames_, 3);
    pnh_.param("offset_startup_delay", offset_startup_delay_, 120.0);
    pnh_.param("map_frame", map_frame_, std::string("map"));
    pnh_.param("base_frame", base_frame_, std::string("base_link"));
    pnh_.param("rotation_enabled", rotation_enabled_, true);
    pnh_.param("rotation_threshold_deg", rotation_threshold_deg_, 90.0);
    pnh_.param("rotation_consecutive_frames", rotation_consecutive_frames_, 3);
    pnh_.param("reset_cooldown", reset_cooldown_, 10.0);
    pnh_.param("max_idle_timeout", max_idle_timeout_, 0.0);
    pnh_.param("cartographer_node_name", cartographer_node_name_, std::string("/cartographer_node"));
    pnh_.param("cartographer_grid_node_name", cartographer_grid_node_name_,
               std::string("/cartographer_occupancy_grid_node"));
    pnh_.param("reset_launch_package", reset_launch_package_, std::string("cartographer_ros"));
    pnh_.param("reset_launch_file", reset_launch_file_,
               std::string("cartographer_localization_runtime.launch"));
    pnh_.param("config_dir", config_dir_, std::string());
    pnh_.param("config_file", config_file_, std::string());
    pnh_.param("load_state_filename", load_state_filename_, std::string());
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
    last_reset_time_ = ros::Time::now().toSec();
    node_start_time_ = last_reset_time_;
    if (imu_enabled_) {
      imu_sub_ = nh_.subscribe(imu_topic_, 20, &CartographerImuScoreGuard::imu_callback, this);
    }
    if (score_enabled_) {
      score_sub_ = nh_.subscribe(score_topic_, 1000, &CartographerImuScoreGuard::score_callback, this);
    }
    if (offset_enabled_ || rotation_enabled_) {
      tf_buffer_.reset(new tf2_ros::Buffer());
      tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));
      offset_timer_ =
          nh_.createTimer(ros::Duration(0.1), &CartographerImuScoreGuard::offset_timer_callback, this);
    }
    if (max_idle_timeout_ > 0.0) {
      idle_timer_ =
          nh_.createTimer(ros::Duration(10.0), &CartographerImuScoreGuard::idle_timeout_callback, this);
    }
    const std::string idle_suffix =
        max_idle_timeout_ > 0.0 ? " (" + n0(max_idle_timeout_) + "s)" : std::string();
    ROS_INFO(
        "CartographerImuScoreGuard: IMU=%s (|roll|>%sdeg or |pitch|>%sdeg), Score=%s (thr=%s, frames=%d), "
        "Offset=%s (thr=%sm, frames=%d, delay=%ss), Rotation=%s (thr=%sdeg, frames=%d), MaxIdleTimeout=%s%s",
        imu_enabled_ ? "ON" : "OFF", n0(fall_roll_threshold_deg_).c_str(),
        n0(fall_pitch_threshold_deg_).c_str(), score_enabled_ ? "ON" : "OFF", n2(score_threshold_).c_str(),
        score_consecutive_frames_, offset_enabled_ ? "ON" : "OFF", n2(offset_threshold_).c_str(),
        offset_consecutive_frames_, n0(offset_startup_delay_).c_str(), rotation_enabled_ ? "ON" : "OFF",
        n0(rotation_threshold_deg_).c_str(), rotation_consecutive_frames_,
        max_idle_timeout_ > 0.0 ? "ON" : "OFF", idle_suffix.c_str());
  }

 private:
  void kill_node_if_running(const std::string& node_name) {
    try {
      process_->kill_node(node_name);
    } catch (const std::exception& exc) {
      ROS_WARN("Failed to kill %s: %s", node_name.c_str(), exc.what());
    }
  }

  void do_hard_reset(const std::string& reason, const std::string& source) {
    state_ = kRecovering;
    hard_resetting_ = true;
    last_reset_time_ = ros::Time::now().toSec();
    ROS_WARN("[%s] HARD RESET: %s", source.c_str(), reason.c_str());
    if (launch_pid_ > 0 && process_->is_running(launch_pid_)) {
      try {
        process_->terminate_group(launch_pid_);
      } catch (const std::exception&) {
      }
    }
    kill_node_if_running(cartographer_grid_node_name_);
    kill_node_if_running(cartographer_node_name_);
    sleep_sec(1.0);
    const std::vector<std::string> cmd = {
        "roslaunch",
        reset_launch_package_,
        reset_launch_file_,
        "configuration_directory:=" + config_dir_,
        "configuration_basename:=" + config_file_,
        "load_state_filename:=" + load_state_filename_,
        "launch_rviz:=false",
    };
    std::ostringstream joined;
    for (size_t i = 0; i < cmd.size(); ++i) {
      if (i != 0) {
        joined << " ";
      }
      joined << cmd[i];
    }
    ROS_WARN("[%s] HARD RESET: relaunch: %s", source.c_str(), joined.str().c_str());
    launch_pid_ = process_->launch(cmd);
    hard_resetting_ = false;
    state_ = kIdle;
    score_low_count_ = 0;
    node_start_time_ = ros::Time::now().toSec();
    have_position_ = false;
    offset_violation_count_ = 0;
    have_yaw_ = false;
    rotation_violation_count_ = 0;
    ROS_WARN("[%s] HARD RESET: relaunch started.", source.c_str());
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
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rpy(msg.orientation, roll, pitch, yaw);
    const double roll_deg = std::abs(roll * 180.0 / M_PI);
    const double pitch_deg = std::abs(pitch * 180.0 / M_PI);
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
        ROS_WARN("IMU UPRIGHT CONFIRMED: |roll|=%sdeg, |pitch|=%sdeg after %ss. Triggering recovery.",
                 n1(roll_deg).c_str(), n1(pitch_deg).c_str(), n1(pending_elapsed).c_str());
        do_hard_reset(reason, "IMU");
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
    }
  }

  void score_callback(const std_msgs::Float32::ConstPtr& msg) {
    try {
      handle_score(msg->data);
    } catch (const std::exception& exc) {
      ROS_ERROR("bad callback: %s", exc.what());
    }
  }

  void handle_score(double data) {
    if (state_ == kFallen || state_ == kRecovering || hard_resetting_) {
      return;
    }
    const double now = ros::Time::now().toSec();
    if (now - last_reset_time_ < reset_cooldown_) {
      return;
    }
    if (data < score_threshold_) {
      score_low_count_ += 1;
      ROS_DEBUG("Score low: %s < %s, count=%d/%d", n3(data).c_str(), n3(score_threshold_).c_str(),
                score_low_count_, score_consecutive_frames_);
      if (score_low_count_ >= score_consecutive_frames_) {
        ROS_WARN("SCORE TRIGGER: Score < %s for %d consecutive frames (last=%s)",
                 n3(score_threshold_).c_str(), score_low_count_, n3(data).c_str());
        do_hard_reset("score=" + n3(data) + " < " + n3(score_threshold_) + " for " +
                          std::to_string(score_low_count_) + " frames",
                      "SCORE");
      }
    } else {
      if (score_low_count_ > 0) {
        ROS_INFO("Score recovered to %s, resetting count", n3(data).c_str());
      }
      score_low_count_ = 0;
    }
  }

  void offset_timer_callback(const ros::TimerEvent&) {
    try {
      handle_offset();
    } catch (const std::exception& exc) {
      ROS_ERROR("bad callback: %s", exc.what());
    }
  }

  void handle_offset() {
    if (state_ == kFallen || state_ == kRecovering || hard_resetting_) {
      return;
    }
    const double now = ros::Time::now().toSec();
    if (now - last_reset_time_ < reset_cooldown_) {
      return;
    }
    if (now - node_start_time_ < offset_startup_delay_) {
      have_position_ = false;
      offset_violation_count_ = 0;
      have_yaw_ = false;
      rotation_violation_count_ = 0;
      return;
    }
    geometry_msgs::TransformStamped trans;
    try {
      trans = tf_buffer_->lookupTransform(map_frame_, base_frame_, ros::Time(0), ros::Duration(1.0));
    } catch (const tf2::TransformException&) {
      have_position_ = false;
      offset_violation_count_ = 0;
      have_yaw_ = false;
      rotation_violation_count_ = 0;
      return;
    }
    const double x = trans.transform.translation.x;
    const double y = trans.transform.translation.y;
    if (offset_enabled_) {
      check_offset(x, y);
    }
    if (rotation_enabled_) {
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      rpy(trans.transform.rotation, roll, pitch, yaw);
      check_rotation(yaw);
    }
  }

  void check_offset(double x, double y) {
    if (!have_position_) {
      have_position_ = true;
      last_x_ = x;
      last_y_ = y;
      return;
    }
    const double dx = x - last_x_;
    const double dy = y - last_y_;
    const double dist = std::hypot(dx, dy);
    if (dist > offset_threshold_) {
      offset_violation_count_ += 1;
      ROS_WARN("OFFSET JUMP: dist=%sm > thr=%sm (ref=(%s,%s)), count=%d/%d", n3(dist).c_str(),
               n3(offset_threshold_).c_str(), n3(last_x_).c_str(), n3(last_y_).c_str(),
               offset_violation_count_, offset_consecutive_frames_);
    } else {
      if (offset_violation_count_ > 0) {
        ROS_INFO("Offset normal: dist=%sm, resetting count", n3(dist).c_str());
      }
      offset_violation_count_ = 0;
      last_x_ = x;
      last_y_ = y;
    }
    if (offset_violation_count_ >= offset_consecutive_frames_) {
      ROS_WARN("OFFSET TRIGGER: Position jump > %sm for %d consecutive frames (ref=(%s,%s), current=(%s,%s))",
               n3(offset_threshold_).c_str(), offset_violation_count_, n3(last_x_).c_str(),
               n3(last_y_).c_str(), n3(x).c_str(), n3(y).c_str());
      do_hard_reset("position jump=" + n3(dist) + "m > " + n3(offset_threshold_) + "m for " +
                        std::to_string(offset_violation_count_) + " frames",
                    "OFFSET");
      have_position_ = false;
      offset_violation_count_ = 0;
    }
  }

  void check_rotation(double yaw) {
    if (!have_yaw_) {
      have_yaw_ = true;
      last_yaw_ = yaw;
      return;
    }
    double dyaw = std::abs(yaw - last_yaw_);
    if (dyaw > M_PI) {
      dyaw = 2.0 * M_PI - dyaw;
    }
    const double dyaw_deg = dyaw * 180.0 / M_PI;
    if (dyaw_deg > rotation_threshold_deg_) {
      rotation_violation_count_ += 1;
      ROS_WARN("ROTATION JUMP: |Δyaw|=%sdeg > thr=%sdeg (ref=%sdeg), count=%d/%d", n1(dyaw_deg).c_str(),
               n0(rotation_threshold_deg_).c_str(), n1(last_yaw_ * 180.0 / M_PI).c_str(),
               rotation_violation_count_, rotation_consecutive_frames_);
    } else {
      if (rotation_violation_count_ > 0) {
        ROS_INFO("Rotation normal: |Δyaw|=%sdeg, resetting count", n1(dyaw_deg).c_str());
      }
      rotation_violation_count_ = 0;
      last_yaw_ = yaw;
    }
    if (rotation_violation_count_ >= rotation_consecutive_frames_) {
      ROS_WARN("ROTATION TRIGGER: |Δyaw| > %sdeg for %d consecutive frames (ref=%sdeg, current=%sdeg)",
               n0(rotation_threshold_deg_).c_str(), rotation_violation_count_,
               n1(last_yaw_ * 180.0 / M_PI).c_str(), n1(yaw * 180.0 / M_PI).c_str());
      do_hard_reset("yaw jump=" + n1(dyaw_deg) + "deg > " + n0(rotation_threshold_deg_) + "deg for " +
                        std::to_string(rotation_violation_count_) + " frames",
                    "ROTATION");
      have_yaw_ = false;
      rotation_violation_count_ = 0;
    }
  }

  void idle_timeout_callback(const ros::TimerEvent&) {
    if (state_ == kFallen || state_ == kRecovering || hard_resetting_ || max_idle_timeout_ <= 0.0) {
      return;
    }
    const double idle = ros::Time::now().toSec() - last_reset_time_;
    if (idle >= max_idle_timeout_) {
      ROS_WARN("MAX IDLE TIMEOUT: no reset for %ss (threshold=%ss). Triggering preventive restart.",
               n0(idle).c_str(), n0(max_idle_timeout_).c_str());
      try {
        do_hard_reset("idle timeout: no reset for " + n0(idle) + "s", "IDLE_TIMEOUT");
      } catch (const std::exception& exc) {
        ROS_ERROR("bad callback: %s", exc.what());
      }
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  ros::Subscriber imu_sub_;
  ros::Subscriber score_sub_;
  ros::Timer offset_timer_;
  ros::Timer idle_timer_;
  std::unique_ptr<guard_process::ProcessController> process_;
  bool imu_enabled_ = true;
  std::string imu_topic_;
  double fall_roll_threshold_deg_ = 20.0;
  double fall_pitch_threshold_deg_ = 30.0;
  double upright_roll_threshold_deg_ = 5.0;
  double upright_pitch_threshold_deg_ = 10.0;
  int upright_confirm_frames_ = 5;
  double min_pending_duration_ = 1.5;
  bool score_enabled_ = true;
  std::string score_topic_;
  double score_threshold_ = 0.60;
  int score_consecutive_frames_ = 10;
  bool offset_enabled_ = true;
  double offset_threshold_ = 0.50;
  int offset_consecutive_frames_ = 3;
  double offset_startup_delay_ = 120.0;
  std::string map_frame_;
  std::string base_frame_;
  bool rotation_enabled_ = true;
  double rotation_threshold_deg_ = 90.0;
  int rotation_consecutive_frames_ = 3;
  double reset_cooldown_ = 10.0;
  double max_idle_timeout_ = 0.0;
  std::string cartographer_node_name_;
  std::string cartographer_grid_node_name_;
  std::string reset_launch_package_;
  std::string reset_launch_file_;
  std::string config_dir_;
  std::string config_file_;
  std::string load_state_filename_;
  int state_ = kIdle;
  double last_reset_time_ = 0.0;
  int launch_pid_ = 0;
  bool hard_resetting_ = false;
  std::string pending_reset_reason_;
  double pending_reset_since_ = 0.0;
  int upright_confirm_count_ = 0;
  int score_low_count_ = 0;
  double node_start_time_ = 0.0;
  bool have_position_ = false;
  double last_x_ = 0.0;
  double last_y_ = 0.0;
  int offset_violation_count_ = 0;
  bool have_yaw_ = false;
  double last_yaw_ = 0.0;
  int rotation_violation_count_ = 0;
};

}  // namespace

void on_term(int) { ros::shutdown(); }

int main(int argc, char** argv) {
  ros::init(argc, argv, "cartographer_guard_imu_score");
  std::signal(SIGTERM, on_term);
  CartographerImuScoreGuard node;
  ros::spin();
  return 0;
}
