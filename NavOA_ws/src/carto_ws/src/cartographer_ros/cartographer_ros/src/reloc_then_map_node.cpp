#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <map>
#include <sstream>
#include <string>
#include <tuple>

#include <cartographer_ros_msgs/FinishTrajectory.h>
#include <cartographer_ros_msgs/GetTrajectoryStates.h>
#include <cartographer_ros_msgs/StartTrajectory.h>
#include <cartographer_ros_msgs/StatusResponse.h>
#include <cartographer_ros_msgs/SubmapList.h>
#include <cartographer_ros_msgs/WriteState.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/transform_listener.h>

namespace {

std::atomic<int> g_stop{0};

void on_signal(int) { g_stop.store(1); }

constexpr int kActive = 0;
constexpr int kFinished = 1;
constexpr int kFrozen = 2;

double quat_yaw(const geometry_msgs::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double python_round(double value) {
  if (!std::isfinite(value)) {
    return value;
  }
  const double floor_v = std::floor(value);
  const double diff = value - floor_v;
  if (diff > 0.5) {
    return std::ceil(value);
  }
  if (diff < 0.5) {
    return floor_v;
  }
  const long long n = static_cast<long long>(floor_v);
  return (n % 2 == 0) ? floor_v : std::ceil(value);
}

double round_digits(double value, int digits) {
  const double scale = std::pow(10.0, digits);
  return python_round(value * scale) / scale;
}

std::string format_py_0f(double value) {
  const double rounded = python_round(value);
  std::ostringstream out;
  out << static_cast<long long>(rounded);
  return out.str();
}

std::string yaml_float(double value) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.10f", value);
  std::string text(buf);
  while (text.size() > 1 && text.back() == '0') {
    text.pop_back();
  }
  if (!text.empty() && text.back() == '.') {
    text.push_back('0');
  }
  return text;
}

class RelocThenMap {
 public:
  RelocThenMap() : pnh_("~"), tf_buffer_(ros::Duration(10.0)), tf_listener_(tf_buffer_) {
    pnh_.param("configuration_directory", config_dir_, std::string());
    pnh_.param("reloc_config", reloc_config_, std::string("livox_2d_reloc.lua"));
    pnh_.param("map_config", map_config_, std::string("livox_2d_map_continue.lua"));
    pnh_.param("start_srv", start_srv_name_, std::string("/start_trajectory"));
    pnh_.param("finish_srv", finish_srv_name_, std::string("/finish_trajectory"));
    pnh_.param("write_srv", write_srv_name_, std::string("/write_state"));
    pnh_.param("states_srv", states_srv_name_, std::string("/get_trajectory_states"));
    pnh_.param("tracked_pose_topic", tracked_pose_topic_, std::string("/tracked_pose"));
    pnh_.param("initial_pose_topic", init_pose_topic_, std::string());
    pnh_.param("localize_seconds", localize_seconds_, 15.0);
    pnh_.param("tracking_frame", tracking_frame_, std::string("base_footprint"));
    pnh_.param("map_frame", map_frame_, std::string("map"));
    pnh_.param("tf_timeout", tf_timeout_, 1.0);
    has_init_x_ = pnh_.hasParam("initial_pose_x");
    has_init_y_ = pnh_.hasParam("initial_pose_y");
    has_init_yaw_ = pnh_.hasParam("initial_pose_yaw_deg");
    if (has_init_x_) {
      pnh_.getParam("initial_pose_x", init_pose_x_);
    }
    if (has_init_y_) {
      pnh_.getParam("initial_pose_y", init_pose_y_);
    }
    if (has_init_yaw_) {
      pnh_.getParam("initial_pose_yaw_deg", init_pose_yaw_deg_);
    }
    pnh_.param("initial_pose_timeout", init_pose_timeout_, 15.0);
    pnh_.param("output_dir", output_dir_, std::string());
    pnh_.param("output_name", output_name_, std::string("map_continued"));
    pnh_.param("auto_save_on_exit", auto_save_on_exit_, false);

    start_srv_ = nh_.serviceClient<cartographer_ros_msgs::StartTrajectory>(start_srv_name_);
    finish_srv_ = nh_.serviceClient<cartographer_ros_msgs::FinishTrajectory>(finish_srv_name_);
    write_srv_ = nh_.serviceClient<cartographer_ros_msgs::WriteState>(write_srv_name_);
    states_srv_ = nh_.serviceClient<cartographer_ros_msgs::GetTrajectoryStates>(states_srv_name_);

    tracked_pose_sub_ =
        nh_.subscribe(tracked_pose_topic_, 1, &RelocThenMap::on_tracked_pose, this);
    submap_sub_ = nh_.subscribe("/submap_list", 1, &RelocThenMap::on_submap_list, this);
    if (!init_pose_topic_.empty()) {
      init_pose_sub_ = nh_.subscribe(init_pose_topic_, 1, &RelocThenMap::on_init_pose, this);
    }

    state_pub_ = nh_.advertise<std_msgs::String>("/reloc_then_map/state", 1, true);
    loc_pub_ = nh_.advertise<std_msgs::Bool>("/reloc_then_map/localized", 1, true);
    status_pub_ = nh_.advertise<std_msgs::String>("/reloc_then_map/status", 1, true);
    locked_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/reloc_then_map/locked_pose", 1, true);
    save_srv_ = nh_.advertiseService("/reloc_then_map/save_map", &RelocThenMap::on_save_map, this);
    proceed_srv_ = nh_.advertiseService("/reloc_then_map/proceed", &RelocThenMap::on_proceed, this);
    set_state(kIdle, "waiting for cartographer_node");
  }

  void run() {
    ros::Rate rate(10.0);
    while (ros::ok() && !g_stop.load()) {
      publish_runtime();
      if (state_ == kIdle) {
        if (!ros::service::waitForService(start_srv_name_, ros::Duration(1.0)) ||
            !ros::service::waitForService(states_srv_name_, ros::Duration(1.0))) {
          ROS_INFO_THROTTLE(5.0, "[reloc_then_map] waiting for cartographer_node services ...");
          rate.sleep();
          ros::spinOnce();
          continue;
        }
        free_unused_trajectories();
        sleep_spin(0.5);
        if (!ros::ok() || g_stop.load()) {
          break;
        }
        map_traj_id_valid_ = resolve_map_trajectory(map_traj_id_);
        if (!map_traj_id_valid_) {
          set_state(kError, "no FROZEN/FINISHED map trajectory found");
          rate.sleep();
          ros::spinOnce();
          continue;
        }
        ROS_INFO("[reloc_then_map] map reference trajectory = %d", map_traj_id_);
        if (has_init_x_ || !init_pose_topic_.empty()) {
          const double deadline = ros::Time::now().toSec() + init_pose_timeout_;
          while (!init_pose_ready() && ros::Time::now().toSec() < deadline && ros::ok()) {
            rate.sleep();
            ros::spinOnce();
          }
          if (!init_pose_ready()) {
            ROS_WARN("[reloc_then_map] no initial pose within %.0fs -> pure global relocalization",
                     init_pose_timeout_);
          }
        }
        start_reloc();
      } else if (state_ == kRelocating) {
        if (!transitioning_ &&
            (ros::Time::now().toSec() - traj_start_time_) >= localize_seconds_) {
          transitioning_ = true;
          double x = 0.0;
          double y = 0.0;
          double yaw = 0.0;
          if (!capture_tf_pose(x, y, yaw)) {
            transitioning_ = false;
            std::ostringstream status;
            status << "TF capture failed after " << format_py_0f(localize_seconds_)
                   << "s (map->" << tracking_frame_ << " not published)";
            set_state(kError, status.str());
            rate.sleep();
            ros::spinOnce();
            continue;
          }
          save_locked_pose(x, y, yaw);
          std::ostringstream status;
          status << "localized after " << format_py_0f(localize_seconds_) << "s; TF saved";
          set_state(kRelocated, status.str());
          finish_reloc_start_map();
        }
      } else if (state_ == kError) {
        ROS_WARN_THROTTLE(10.0,
                          "[reloc_then_map] in ERROR state; call /reloc_then_map/proceed to retry");
      }
      rate.sleep();
      ros::spinOnce();
    }
  }

  void on_shutdown() {
    if (auto_save_on_exit_ && state_ == kMapping) {
      try {
        cartographer_ros_msgs::WriteState wreq;
        wreq.request.filename = output_filename();
        wreq.request.include_unfinished_submaps = true;
        if (!write_srv_.call(wreq)) {
          throw std::runtime_error("service call failed");
        }
        ROS_INFO("[reloc_then_map] auto-saved map -> %s", wreq.request.filename.c_str());
      } catch (const std::exception& ex) {
        ROS_ERROR("[reloc_then_map] auto-save failed: %s", ex.what());
      }
    }
  }

 private:
  static constexpr const char* kIdle = "IDLE";
  static constexpr const char* kRelocating = "RELOCATING";
  static constexpr const char* kRelocated = "RELOCATED";
  static constexpr const char* kMapping = "MAPPING";
  static constexpr const char* kError = "ERROR";

  void on_tracked_pose(const geometry_msgs::PoseStamped::ConstPtr& msg) { last_tracked_pose_ = msg; }

  void on_init_pose(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    if (!init_pose_valid_) {
      init_pose_x_value_ = msg->pose.position.x;
      init_pose_y_value_ = msg->pose.position.y;
      init_pose_yaw_value_ = quat_yaw(msg->pose.orientation);
      init_pose_valid_ = true;
    }
    topic_pose_received_ = true;
  }

  void on_submap_list(const cartographer_ros_msgs::SubmapList::ConstPtr& msg) {
    for (const auto& entry : msg->submap) {
      if (entry.submap_index == 0) {
        first_submap_pose_[entry.trajectory_id] =
            std::make_tuple(entry.pose.position.x, entry.pose.position.y, quat_yaw(entry.pose.orientation));
      }
    }
  }

  void publish_runtime() {
    const double now = ros::Time::now().toSec();
    if (now - state_pub_time_ < 0.2) {
      return;
    }
    state_pub_time_ = now;
    std_msgs::Bool msg;
    msg.data = (state_ == kRelocated || state_ == kMapping);
    loc_pub_.publish(msg);
  }

  void set_state(const std::string& state, const std::string& status) {
    state_ = state;
    std_msgs::String state_msg;
    state_msg.data = state;
    state_pub_.publish(state_msg);
    std_msgs::String status_msg;
    status_msg.data = status;
    status_pub_.publish(status_msg);
    ROS_INFO("[reloc_then_map] STATE=%s : %s", state.c_str(), status.c_str());
  }

  bool rc(const cartographer_ros_msgs::StatusResponse& status, const std::string& prefix) {
    if (status.code == 0) {
      return true;
    }
    ROS_WARN("[reloc_then_map] %s failed: code=%u msg=%s", prefix.c_str(), status.code,
             status.message.c_str());
    return false;
  }

  bool get_states(cartographer_ros_msgs::TrajectoryStates& states) {
    cartographer_ros_msgs::GetTrajectoryStates srv;
    if (!states_srv_.call(srv)) {
      ROS_WARN("[reloc_then_map] get_trajectory_states error: service call failed");
      return false;
    }
    states = srv.response.trajectory_states;
    return true;
  }

  void free_unused_trajectories() {
    cartographer_ros_msgs::TrajectoryStates states;
    if (!get_states(states)) {
      return;
    }
    const size_t count = std::min(states.trajectory_id.size(), states.trajectory_state.size());
    for (size_t i = 0; i < count; ++i) {
      if (states.trajectory_state[i] == kActive) {
        const int tid = states.trajectory_id[i];
        ROS_INFO("[reloc_then_map] finishing loaded ACTIVE trajectory %d to free its topics", tid);
        cartographer_ros_msgs::FinishTrajectory srv;
        srv.request.trajectory_id = tid;
        if (!finish_srv_.call(srv)) {
          ROS_WARN("[reloc_then_map] finish_trajectory(%d) error: service call failed", tid);
        }
      }
    }
  }

  bool resolve_map_trajectory(int& traj_id) {
    cartographer_ros_msgs::TrajectoryStates states;
    if (!get_states(states)) {
      return false;
    }
    const size_t count = std::min(states.trajectory_id.size(), states.trajectory_state.size());
    int frozen = 0;
    int finished = 0;
    bool have_frozen = false;
    bool have_finished = false;
    for (size_t i = 0; i < count; ++i) {
      if (!have_frozen && states.trajectory_state[i] == kFrozen) {
        frozen = states.trajectory_id[i];
        have_frozen = true;
      }
      if (!have_finished && states.trajectory_state[i] == kFinished) {
        finished = states.trajectory_id[i];
        have_finished = true;
      }
    }
    if (have_frozen) {
      traj_id = frozen;
      return true;
    }
    if (have_finished) {
      traj_id = finished;
      return true;
    }
    return false;
  }

  bool relative_pose(double mx, double my, double myaw, int ref_traj, double& lx, double& ly,
                     double& lyaw) const {
    const auto found = first_submap_pose_.find(ref_traj);
    if (found == first_submap_pose_.end()) {
      return false;
    }
    const double rx = std::get<0>(found->second);
    const double ry = std::get<1>(found->second);
    const double ryaw = std::get<2>(found->second);
    const double c = std::cos(ryaw);
    const double s = std::sin(ryaw);
    const double dx = mx - rx;
    const double dy = my - ry;
    lx = c * dx + s * dy;
    ly = -s * dx + c * dy;
    lyaw = myaw - ryaw;
    return true;
  }

  void start_reloc() {
    cartographer_ros_msgs::StartTrajectory req;
    req.request.configuration_directory = config_dir_;
    req.request.configuration_basename = reloc_config_;
    if (init_pose_valid_ && map_traj_id_valid_) {
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      if (relative_pose(init_pose_x_value_, init_pose_y_value_, init_pose_yaw_value_, map_traj_id_, x, y,
                        yaw)) {
        req.request.use_initial_pose = true;
        req.request.relative_to_trajectory_id = map_traj_id_;
        req.request.initial_pose.position.x = x;
        req.request.initial_pose.position.y = y;
        req.request.initial_pose.orientation.z = std::sin(yaw / 2.0);
        req.request.initial_pose.orientation.w = std::cos(yaw / 2.0);
        ROS_INFO("[reloc_then_map] seed loc at rel=(%.3f, %.3f, %.1f deg)", x, y,
                 yaw * 180.0 / M_PI);
      }
    }
    if (!req.request.use_initial_pose) {
      ROS_INFO("[reloc_then_map] no initial pose -> global relocalization");
    }
    if (!start_srv_.call(req)) {
      set_state(kError, "start_trajectory(localization) error: service call failed");
      return;
    }
    if (!rc(req.response.status, "start_trajectory(localization)")) {
      set_state(kError, "start_trajectory(localization) rejected");
      return;
    }
    loc_traj_id_ = req.response.trajectory_id;
    traj_start_time_ = ros::Time::now().toSec();
    std::ostringstream status;
    status << "relocalizing " << static_cast<int>(localize_seconds_)
           << "s ... traj=" << loc_traj_id_ << " (move robot inside mapped area)";
    set_state(kRelocating, status.str());
  }

  bool capture_tf_pose(double& x, double& y, double& yaw) {
    const std::string frames[2] = {tracking_frame_, "base_link"};
    for (const std::string& frame : frames) {
      try {
        const geometry_msgs::TransformStamped tf = tf_buffer_.lookupTransform(
            map_frame_, frame, ros::Time(0), ros::Duration(tf_timeout_));
        x = tf.transform.translation.x;
        y = tf.transform.translation.y;
        yaw = quat_yaw(tf.transform.rotation);
        return true;
      } catch (const tf2::TransformException& ex) {
        ROS_WARN("[reloc_then_map] TF %s->%s unavailable: %s", map_frame_.c_str(), frame.c_str(),
                 ex.what());
      }
    }
    if (last_tracked_pose_) {
      x = last_tracked_pose_->pose.position.x;
      y = last_tracked_pose_->pose.position.y;
      yaw = quat_yaw(last_tracked_pose_->pose.orientation);
      return true;
    }
    return false;
  }

  void save_locked_pose(double x, double y, double yaw) {
    map_pose_valid_ = true;
    map_pose_x_ = x;
    map_pose_y_ = y;
    map_pose_yaw_ = yaw;
    geometry_msgs::PoseStamped stamped;
    stamped.header.stamp = ros::Time::now();
    stamped.header.frame_id = map_frame_;
    stamped.pose.position.x = x;
    stamped.pose.position.y = y;
    stamped.pose.orientation.z = std::sin(yaw / 2.0);
    stamped.pose.orientation.w = std::cos(yaw / 2.0);
    locked_pose_pub_.publish(stamped);
    ROS_INFO("[reloc_then_map] SAVED CURRENT TF (map->%s): (%.3f, %.3f, %.1f deg)",
             tracking_frame_.c_str(), x, y, yaw * 180.0 / M_PI);
    if (!output_dir_.empty()) {
      try {
        const std::string path = output_dir_ + "/locked_pose.yaml";
        std::ofstream out(path);
        if (!out) {
          throw std::runtime_error("open failed");
        }
        out << "map_frame: " << map_frame_ << "\n";
        out << "tracking_frame: " << tracking_frame_ << "\n";
        out << "x: " << yaml_float(round_digits(x, 6)) << "\n";
        out << "y: " << yaml_float(round_digits(y, 6)) << "\n";
        out << "yaw_deg: " << yaml_float(round_digits(yaw * 180.0 / M_PI, 4)) << "\n";
        ROS_INFO("[reloc_then_map] locked pose written to %s", path.c_str());
      } catch (const std::exception& ex) {
        ROS_WARN("[reloc_then_map] cannot write locked pose file: %s", ex.what());
      }
    }
  }

  void finish_reloc_start_map() {
    if (!map_pose_valid_) {
      ROS_WARN("[reloc_then_map] no locked pose captured -> mapping unpinned");
    }
    cartographer_ros_msgs::FinishTrajectory freq;
    freq.request.trajectory_id = loc_traj_id_;
    if (!finish_srv_.call(freq)) {
      set_state(kError, "finish_trajectory(localization) error: service call failed");
      return;
    }
    if (!rc(freq.response.status, "finish_trajectory(localization)")) {
      set_state(kError, "finish_trajectory(localization) rejected");
      return;
    }
    ROS_INFO("[reloc_then_map] localization trajectory %d finished", loc_traj_id_);
    sleep_spin(0.5);
    start_mapping();
  }

  void start_mapping() {
    cartographer_ros_msgs::StartTrajectory req;
    req.request.configuration_directory = config_dir_;
    req.request.configuration_basename = map_config_;
    if (map_pose_valid_ && map_traj_id_valid_) {
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      if (relative_pose(map_pose_x_, map_pose_y_, map_pose_yaw_, map_traj_id_, x, y, yaw)) {
        req.request.use_initial_pose = true;
        req.request.relative_to_trajectory_id = map_traj_id_;
        req.request.initial_pose.position.x = x;
        req.request.initial_pose.position.y = y;
        req.request.initial_pose.orientation.z = std::sin(yaw / 2.0);
        req.request.initial_pose.orientation.w = std::cos(yaw / 2.0);
        ROS_INFO("[reloc_then_map] seed mapping at rel=(%.3f, %.3f, %.1f deg)", x, y,
                 yaw * 180.0 / M_PI);
      }
    }
    if (!start_srv_.call(req)) {
      set_state(kError, "start_trajectory(mapping) error: service call failed");
      return;
    }
    if (!rc(req.response.status, "start_trajectory(mapping)")) {
      set_state(kError, "start_trajectory(mapping) rejected");
      return;
    }
    mapping_traj_id_ = req.response.trajectory_id;
    std::ostringstream status;
    status << "mapping-continue active (traj=" << mapping_traj_id_
           << "). explore new area, then call /reloc_then_map/save_map";
    set_state(kMapping, status.str());
  }

  bool on_save_map(std_srvs::SetBool::Request&, std_srvs::SetBool::Response& resp) {
    try {
      cartographer_ros_msgs::WriteState wreq;
      wreq.request.filename = output_filename();
      wreq.request.include_unfinished_submaps = true;
      if (!write_srv_.call(wreq)) {
        throw std::runtime_error("service call failed");
      }
      if (rc(wreq.response.status, "write_state")) {
        resp.success = true;
        resp.message = "saved merged map -> " + wreq.request.filename;
      } else {
        resp.success = false;
        resp.message = "write_state non-OK: " + wreq.response.status.message;
      }
    } catch (const std::exception& ex) {
      resp.success = false;
      resp.message = std::string("write_state error: ") + ex.what();
    }
    return true;
  }

  bool on_proceed(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& resp) {
    if (state_ == kRelocating) {
      if (transitioning_) {
        resp.success = false;
        resp.message = "transition already in progress";
        return true;
      }
      transitioning_ = true;
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      if (!capture_tf_pose(x, y, yaw)) {
        transitioning_ = false;
        resp.success = false;
        resp.message = "cannot capture TF pose; is map->base published?";
        return true;
      }
      save_locked_pose(x, y, yaw);
      set_state(kRelocated, "relocalization manually confirmed");
      finish_reloc_start_map();
      resp.success = true;
      resp.message = "manual proceed accepted";
    } else if (state_ == kIdle || state_ == kError) {
      transitioning_ = false;
      set_state(kIdle, "restarting relocalization");
      start_reloc();
      resp.success = true;
      resp.message = "restarted relocalization";
    } else {
      resp.success = false;
      resp.message = "proceed only valid in IDLE/ERROR/RELOCATING (state=" + state_ + ")";
    }
    return true;
  }

  bool init_pose_ready() {
    if (has_init_x_ && has_init_y_) {
      init_pose_x_value_ = init_pose_x_;
      init_pose_y_value_ = init_pose_y_;
      init_pose_yaw_value_ = has_init_yaw_ ? init_pose_yaw_deg_ * M_PI / 180.0 : 0.0;
      init_pose_valid_ = true;
      return true;
    }
    return init_pose_topic_.empty() ? false : topic_pose_received_;
  }

  std::string output_filename() const {
    const std::string name = output_name_ + ".pbstream";
    return output_dir_.empty() ? name : output_dir_ + "/" + name;
  }

  static void sleep_spin(double seconds) {
    const ros::Time end = ros::Time::now() + ros::Duration(seconds);
    while (ros::ok() && !g_stop.load() && ros::Time::now() < end) {
      ros::spinOnce();
      ros::WallDuration(0.01).sleep();
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string config_dir_;
  std::string reloc_config_;
  std::string map_config_;
  std::string start_srv_name_;
  std::string finish_srv_name_;
  std::string write_srv_name_;
  std::string states_srv_name_;
  std::string tracked_pose_topic_;
  std::string init_pose_topic_;
  double localize_seconds_ = 15.0;
  std::string tracking_frame_;
  std::string map_frame_;
  double tf_timeout_ = 1.0;
  bool has_init_x_ = false;
  bool has_init_y_ = false;
  bool has_init_yaw_ = false;
  double init_pose_x_ = 0.0;
  double init_pose_y_ = 0.0;
  double init_pose_yaw_deg_ = 0.0;
  double init_pose_timeout_ = 15.0;
  std::string output_dir_;
  std::string output_name_;
  bool auto_save_on_exit_ = false;
  std::string state_ = kIdle;
  bool map_traj_id_valid_ = false;
  int map_traj_id_ = 0;
  int loc_traj_id_ = 0;
  int mapping_traj_id_ = 0;
  std::map<int, std::tuple<double, double, double>> first_submap_pose_;
  geometry_msgs::PoseStamped::ConstPtr last_tracked_pose_;
  bool map_pose_valid_ = false;
  double map_pose_x_ = 0.0;
  double map_pose_y_ = 0.0;
  double map_pose_yaw_ = 0.0;
  bool init_pose_valid_ = false;
  double init_pose_x_value_ = 0.0;
  double init_pose_y_value_ = 0.0;
  double init_pose_yaw_value_ = 0.0;
  bool topic_pose_received_ = false;
  bool transitioning_ = false;
  double traj_start_time_ = 0.0;
  double state_pub_time_ = 0.0;
  ros::ServiceClient start_srv_;
  ros::ServiceClient finish_srv_;
  ros::ServiceClient write_srv_;
  ros::ServiceClient states_srv_;
  ros::Subscriber tracked_pose_sub_;
  ros::Subscriber submap_sub_;
  ros::Subscriber init_pose_sub_;
  ros::Publisher state_pub_;
  ros::Publisher loc_pub_;
  ros::Publisher status_pub_;
  ros::Publisher locked_pose_pub_;
  ros::ServiceServer save_srv_;
  ros::ServiceServer proceed_srv_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "reloc_then_map", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  RelocThenMap node;
  node.run();
  node.on_shutdown();
  return 0;
}
