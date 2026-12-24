#include "legacy_process_controller.h"

#include <cartographer_ros_msgs/WriteState.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <sys/stat.h>

#include <cctype>
#include <ctime>
#include <memory>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

std::string trim(const std::string& value) {
  size_t begin = 0;
  while (begin < value.size() && std::isspace(static_cast<unsigned char>(value[begin]))) {
    ++begin;
  }
  size_t end = value.size();
  while (end > begin && std::isspace(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  return value.substr(begin, end - begin);
}

std::vector<std::string> split_ws(const std::string& value) {
  std::vector<std::string> parts;
  std::istringstream in(value);
  std::string item;
  while (in >> item) {
    parts.push_back(item);
  }
  return parts;
}

std::string join_from(const std::vector<std::string>& parts, size_t index) {
  std::ostringstream out;
  for (size_t i = index; i < parts.size(); ++i) {
    if (i != index) {
      out << ' ';
    }
    out << parts[i];
  }
  return out.str();
}

std::string normalize(std::string value) {
  for (char& ch : value) {
    if (ch == '_' || ch == ':') {
      ch = ' ';
    } else {
      ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
  }
  return trim(value);
}

bool ends_with(const std::string& value, const std::string& suffix) {
  return value.size() >= suffix.size() &&
         value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string basename_of(const std::string& path) {
  const auto pos = path.find_last_of('/');
  return pos == std::string::npos ? path : path.substr(pos + 1);
}

class MapControl {
 public:
  MapControl(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
      : processes_(make_legacy_process_controller(private_nh)) {
    const std::string package = ros::package::getPath("NavOA_ros");
    std::string save_path = package + "/example/gazebo_limo/maps";
    std::string launch = package + "/example/gazebo_limo/launch/carto_slam.launch";
    private_nh.param("save_path", save_path_, save_path);
    private_nh.param("map_name", map_name_, std::string("limo_map"));
    private_nh.param("mapping_launch", mapping_launch_, launch);
    private_nh.param("save_ros_map", save_ros_map_, false);
    status_pub_ = nh.advertise<std_msgs::String>("/app/map_status", 1, true);
    command_sub_ = nh.subscribe("/app/map_command", 10, &MapControl::on_command, this);
    publish("idle");
  }

 private:
  void publish(const std::string& text) {
    std_msgs::String msg;
    msg.data = text;
    status_pub_.publish(msg);
    ROS_INFO("%s", text.c_str());
  }

  void on_command(const std_msgs::String::ConstPtr& msg) {
    if (!msg || msg->data.empty()) {
      return;
    }
    const std::string command = trim(msg->data);
    const std::vector<std::string> tokens = split_ws(normalize(command));
    if (tokens.empty()) {
      return;
    }
    if (tokens[0] == "start") {
      start_mapping();
      return;
    }
    if (tokens[0] == "stop") {
      stop_mapping();
      return;
    }
    if (tokens[0] == "save") {
      if (tokens.size() == 1) {
        save_map("", save_ros_map_);
        return;
      }
      const std::vector<std::string> original = split_ws(command);
      std::string filename;
      if (original.size() > 2) {
        filename = trim(join_from(original, 2));
      }
      if (tokens[1] == "map" || tokens[1] == "full") {
        save_map(filename, true);
        return;
      }
      if (tokens[1] == "pb" || tokens[1] == "pbstream" || tokens[1] == "stream") {
        save_map(filename, false);
        return;
      }
      const auto split_pos = command.find_first_not_of(" \t\r\n");
      const auto rest = command.find_first_of(" \t\r\n", split_pos);
      filename = rest == std::string::npos ? "" : trim(command.substr(rest));
      save_map(filename, true);
      return;
    }
    std::string filename = command;
    for (char& ch : filename) {
      if (ch == ' ') {
        ch = '_';
      }
    }
    filename = trim(filename);
    if (!filename.empty()) {
      save_map(filename, true);
    } else {
      publish("error: unsupported command");
    }
  }

  void start_mapping() {
    if (mapping_pid_ > 0 && processes_->running(mapping_pid_)) {
      publish("mapping already running");
      return;
    }
    if (access(mapping_launch_.c_str(), F_OK) != 0) {
      publish("error: mapping launch not found");
      return;
    }
    publish("starting mapping");
    try {
      mapping_pid_ = processes_->launch({"roslaunch", mapping_launch_});
      publish("mapping started");
    } catch (const std::exception& ex) {
      ROS_ERROR("start mapping failed: %s", ex.what());
      mapping_pid_ = -1;
      publish("error: cannot start mapping");
    }
  }

  void stop_mapping() {
    if (mapping_pid_ <= 0 || !processes_->running(mapping_pid_)) {
      publish("mapping not running");
      return;
    }
    publish("stopping mapping");
    try {
      processes_->send_signal(mapping_pid_, SIGINT);
      const double deadline = ros::WallTime::now().toSec() + 10.0;
      while (ros::ok() && processes_->running(mapping_pid_) &&
             ros::WallTime::now().toSec() < deadline) {
        ros::WallDuration(0.1).sleep();
      }
      if (processes_->running(mapping_pid_)) {
        processes_->send_signal(mapping_pid_, SIGTERM);
      }
      mapping_pid_ = -1;
      publish("mapping stopped");
    } catch (const std::exception& ex) {
      ROS_ERROR("stop mapping failed: %s", ex.what());
      publish("error: cannot stop mapping");
    }
  }

  void save_map(const std::string& requested, bool save_ros_map) {
    std::string filename = requested;
    if (filename.empty()) {
      const std::time_t now = std::time(nullptr);
      char stamp[32];
      std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
      filename = map_name_ + "_" + stamp + ".pbstream";
    }
    if (!ends_with(filename, ".pbstream")) {
      filename += ".pbstream";
    }
    if (::mkdir(save_path_.c_str(), 0755) != 0 && errno != EEXIST) {
      ROS_ERROR("[map_control] save_map exception: cannot create %s", save_path_.c_str());
      return;
    }
    const std::string full_path = save_path_ + "/" + filename;
    publish("saving map");
    try {
      if (!ros::service::waitForService("/write_state", ros::Duration(30.0))) {
        throw std::runtime_error("/write_state unavailable");
      }
      ros::NodeHandle nh;
      ros::ServiceClient client = nh.serviceClient<cartographer_ros_msgs::WriteState>("/write_state");
      cartographer_ros_msgs::WriteState srv;
      srv.request.filename = full_path;
      srv.request.include_unfinished_submaps = true;
      if (!client.call(srv)) {
        throw std::runtime_error("/write_state call failed");
      }
      if (srv.response.status.code == 0) {
        publish(std::string(save_ros_map ? "saved full map package:" : "saved pbstream:") + full_path);
        if (save_ros_map) {
          save_ros_occupancy(full_path);
        }
      } else {
        publish("error: " + srv.response.status.message);
      }
    } catch (const std::exception& ex) {
      ROS_ERROR("save map failed: %s", ex.what());
      publish("error: save failed");
    }
  }

  void save_ros_occupancy(const std::string& pbstream_path) {
    const std::string base = basename_of(pbstream_path);
    const std::string stem = ends_with(base, ".pbstream") ? base.substr(0, base.size() - 9) : base;
    const std::string output_path = save_path_ + "/" + stem;
    try {
      processes_->run_and_wait({"rosrun", "map_server", "map_saver", "-f", output_path});
      publish("saved map_server:" + output_path);
      update_symlinks(pbstream_path, output_path);
    } catch (const std::exception& ex) {
      ROS_ERROR("map_server save failed: %s", ex.what());
      publish("error: map_server save failed");
    }
  }

  void update_symlinks(const std::string& pbstream_path, const std::string& output_path) {
    link_one(pbstream_path, save_path_ + "/current_map.pbstream");
    link_one(output_path + ".pgm", save_path_ + "/current_map.pgm");
    link_one(output_path + ".yaml", save_path_ + "/current_map.yaml");
  }

  void link_one(const std::string& target, const std::string& link_path) {
    struct stat st;
    if (::lstat(link_path.c_str(), &st) == 0 && (S_ISLNK(st.st_mode) || S_ISREG(st.st_mode))) {
      ::unlink(link_path.c_str());
    }
    if (::symlink(target.c_str(), link_path.c_str()) != 0) {
      ROS_WARN("failed to update current map symlink %s: %s", link_path.c_str(), std::strerror(errno));
    }
  }

  std::unique_ptr<LegacyProcessController> processes_;
  ros::Publisher status_pub_;
  ros::Subscriber command_sub_;
  std::string save_path_;
  std::string map_name_;
  std::string mapping_launch_;
  bool save_ros_map_ = false;
  pid_t mapping_pid_ = -1;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "map_control");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  MapControl node(nh, private_nh);
  ros::spin();
  return 0;
}
