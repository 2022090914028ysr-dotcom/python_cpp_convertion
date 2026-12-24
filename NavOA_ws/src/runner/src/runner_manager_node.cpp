// roscpp node for script/mode_manager.py / script/runner_node.py.
// Graph name is runner_manager. mode_manager.py is only the Python entry wrapper.
//
// Exploration is one child session created by ExplorationProcessSupervisor.
// pkill patterns are recorded and are not executed.
// NavOA, motors, sensors, and Cartographer are not started here.

#include "exploration_supervisor.hpp"
#include "runner_logic.hpp"

#include <cstdio>

#include <cartographer_ros_msgs/FinishTrajectory.h>
#include <cartographer_ros_msgs/GetTrajectoryStates.h>
#include <cartographer_ros_msgs/StartTrajectory.h>
#include <cartographer_ros_msgs/WriteState.h>
#include <actionlib_msgs/GoalID.h>
#include <geometry_msgs/Pose.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>

#include <dirent.h>

#include <csignal>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#include <sys/stat.h>

namespace {

class RosCarto : public runner::CartographerApi {
public:
    explicit RosCarto(ros::NodeHandle node) : node_(std::move(node)) {}

    bool ready(const std::string& service_name) override {
        // exists() does not block. waitForService held the command callback and
        // delayed exploration stop by the service timeout.
        return ros::service::exists(service_name, false);
    }

    bool read_states(std::vector<runner::TrajectoryPoint>& states) override {
        try {
            ros::ServiceClient client =
                node_.serviceClient<cartographer_ros_msgs::GetTrajectoryStates>(
                    "/get_trajectory_states");
            cartographer_ros_msgs::GetTrajectoryStates srv;
            if (!client.call(srv)) {
                return false;
            }
            const auto& ids = srv.response.trajectory_states.trajectory_id;
            const auto& trajectory_state = srv.response.trajectory_states.trajectory_state;
            if (ids.size() != trajectory_state.size()) {
                return false;
            }
            states.clear();
            states.reserve(ids.size());
            for (std::size_t index = 0; index < ids.size(); ++index) {
                runner::TrajectoryPoint point;
                point.id = ids[index];
                point.state = trajectory_state[index];
                states.push_back(point);
            }
            return true;
        } catch (const std::exception&) {
            return false;
        }
    }

    bool finish(int trajectory_id) override {
        try {
            ros::ServiceClient client =
                node_.serviceClient<cartographer_ros_msgs::FinishTrajectory>("/finish_trajectory");
            cartographer_ros_msgs::FinishTrajectory srv;
            srv.request.trajectory_id = trajectory_id;
            if (!client.call(srv)) {
                return false;
            }
            return srv.response.status.code == 0;
        } catch (const std::exception&) {
            return false;
        }
    }

    bool start(const runner::StartRequest& request, int& trajectory_id) override {
        try {
            ros::ServiceClient client =
                node_.serviceClient<cartographer_ros_msgs::StartTrajectory>("/start_trajectory");
            cartographer_ros_msgs::StartTrajectory srv;
            srv.request.configuration_directory = request.configuration_directory;
            srv.request.configuration_basename = request.configuration_basename;
            srv.request.use_initial_pose = request.use_initial_pose;
            srv.request.relative_to_trajectory_id = request.relative_to;
            if (request.use_initial_pose) {
                srv.request.initial_pose.position.x = request.initial_pose.x;
                srv.request.initial_pose.position.y = request.initial_pose.y;
                srv.request.initial_pose.position.z = request.initial_pose.z;
                srv.request.initial_pose.orientation.x = request.initial_pose.qx;
                srv.request.initial_pose.orientation.y = request.initial_pose.qy;
                srv.request.initial_pose.orientation.z = request.initial_pose.qz;
                srv.request.initial_pose.orientation.w = request.initial_pose.qw;
            }
            if (!client.call(srv) || srv.response.status.code != 0) {
                return false;
            }
            trajectory_id = srv.response.trajectory_id;
            return true;
        } catch (const std::exception&) {
            return false;
        }
    }

    bool write_state(const std::string& filename) override {
        try {
            ros::ServiceClient client =
                node_.serviceClient<cartographer_ros_msgs::WriteState>("/write_state");
            cartographer_ros_msgs::WriteState srv;
            srv.request.filename = filename;
            srv.request.include_unfinished_submaps = true;
            if (!client.call(srv)) {
                return false;
            }
            return srv.response.status.code == 0;
        } catch (const std::exception&) {
            return false;
        }
    }

private:
    ros::NodeHandle node_;
};

class SupervisedExploration : public runner::ExplorationControl {
public:
    explicit SupervisedExploration(runner::SupervisorOptions options)
        : supervisor_(std::move(options)) {}

    void launch() override { supervisor_.launch(); }
    void stop() override { supervisor_.stop(); }

private:
    runner::ExplorationProcessSupervisor supervisor_;
};

// Owns the Cartographer child: kills any running instance, then relaunches it
// with the requested mode/map. Cartographer is never booted by the runner; it
// only starts when a mode command arrives.
class SupervisedCartographer : public runner::CartographerControl {
public:
    explicit SupervisedCartographer(runner::SupervisorOptions options)
        : supervisor_(std::move(options)) {}

    bool start_mapping() override {
        return start_with({"roslaunch", "runner", "cartographer.launch", "mode:=mapping"});
    }

    bool start_localization(const runner::MapPaths& map) override {
        return start_with({"roslaunch", "runner", "cartographer.launch",
                           "mode:=localization",
                           "pbstream_file:=" + map.pbstream,
                           "map_yaml:=" + map.yaml});
    }

    void stop() override { supervisor_.stop(); }
    bool running() const override { return supervisor_.running(); }

private:
    bool start_with(std::vector<std::string> argv) {
        if (supervisor_.running()) {
            supervisor_.stop();
            if (supervisor_.running()) {
                return false;
            }
        }
        supervisor_.set_command(std::move(argv));
        supervisor_.launch();
        return supervisor_.running();
    }

    runner::ExplorationProcessSupervisor supervisor_;
};

class LoggingShutdown : public runner::ShutdownHooks {
public:
    void note_pkill(const std::vector<std::string>& patterns) override {
        for (const std::string& pattern : patterns) {
            ROS_WARN("pkill recorded not executed: %s", pattern.c_str());
            std::fprintf(stderr, "pkill recorded not executed: %s\n", pattern.c_str());
        }
        std::fflush(stderr);
        inner_.note_pkill(patterns);
    }

private:
    runner::RecordingShutdown inner_;
};

std::vector<std::string> list_pbstreams(const std::string& directory) {
    std::vector<std::string> files;
    DIR* dir = ::opendir(directory.c_str());
    if (dir == nullptr) {
        return files;
    }
    while (dirent* entry = ::readdir(dir)) {
        const std::string name = entry->d_name;
        if (name.size() >= 9 && name.compare(name.size() - 9, 9, ".pbstream") == 0) {
            files.push_back(name);
        }
    }
    ::closedir(dir);
    return files;
}

bool file_exists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

double file_mtime(const std::string& path) {
    struct stat st;
    if (::stat(path.c_str(), &st) != 0) {
        return -1.0;
    }
    return static_cast<double>(st.st_mtime);
}

std::string strip_suffix(std::string value, const char* suffix) {
    const std::size_t len = std::strlen(suffix);
    if (value.size() > len && value.compare(value.size() - len, len, suffix) == 0) {
        value.erase(value.size() - len);
    }
    return value;
}

// Resolve a map name to a .pbstream + .yaml pair. An empty name, or a name
// that has no complete pair, falls back to the most recently saved complete map.
std::optional<runner::MapPaths> resolve_map_file(const std::string& directory,
                                                 const std::string& name) {
    std::string key = strip_suffix(strip_suffix(name, ".pbstream"), ".yaml");

    if (!key.empty()) {
        runner::MapPaths map;
        map.pbstream = directory + "/" + key + ".pbstream";
        map.yaml = directory + "/" + key + ".yaml";
        if (file_exists(map.pbstream) && file_exists(map.yaml)) {
            return map;
        }
    }

    std::optional<runner::MapPaths> latest;
    double latest_mtime = -1.0;
    DIR* dir = ::opendir(directory.c_str());
    if (dir != nullptr) {
        while (dirent* entry = ::readdir(dir)) {
            const std::string n = entry->d_name;
            if (n.size() <= 9 || n.compare(n.size() - 9, 9, ".pbstream") != 0) {
                continue;
            }
            const std::string base = n.substr(0, n.size() - 9);
            const std::string pb = directory + "/" + n;
            const std::string ym = directory + "/" + base + ".yaml";
            if (!file_exists(ym)) {
                continue;
            }
            const double t = file_mtime(pb);
            if (t > latest_mtime) {
                latest_mtime = t;
                latest = runner::MapPaths{pb, ym};
            }
        }
        ::closedir(dir);
    }
    return latest;
}

// Render the .pgm + .yaml for a saved .pbstream so map_server can serve /map.
// map_saver subscribes to /map and exits after writing; timeout guards a hang.
bool run_map_saver(const std::string& stem) {
    const std::string command = "timeout 20 rosrun map_server map_saver -f '" + stem + "'";
    ROS_INFO("[Runner] saving navigation map: %s.{pgm,yaml}", stem.c_str());
    const int status = std::system(command.c_str());
    if (status != 0) {
        ROS_WARN("[Runner] map_saver failed (status=%d) for %s", status, stem.c_str());
        return false;
    }
    return true;
}

bool resolve_config(const ros::NodeHandle& node, runner::RunnerConfig& config, std::string& error) {
    const bool has_config = node.getParam("config_dir", config.config_directory);
    const bool has_map = node.getParam("map_save_dir", config.map_save_directory);
    if (!has_config || !has_map) {
        const std::string cartographer = ros::package::getPath("cartographer_ros");
        if (cartographer.empty()) {
            error = "cartographer_ros is not on ROS_PACKAGE_PATH and ~config_dir or ~map_save_dir is unset";
            return false;
        }
        if (!has_config) {
            config.config_directory = cartographer + "/configuration_files";
        }
        if (!has_map) {
            config.map_save_directory = runner::normpath(cartographer + "/../../../map");
        }
    }
    node.param("config_mapping", config.config_mapping, std::string("livox_2d.lua"));
    node.param("config_localization", config.config_localization,
               std::string("livox_2d_localization.lua"));
    node.param("map_frame", config.map_frame, std::string("map"));
    node.param("base_frame", config.base_frame, std::string("base_link"));
    node.param("tf_timeout", config.tf_timeout, 1.0);
    return true;
}

class RunnerManagerNode {
public:
    RunnerManagerNode(runner::RunnerConfig config, runner::SupervisorOptions explore,
                      runner::SupervisorOptions cartographer)
        : listener_(buffer_),
          carto_(ros::NodeHandle()),
          exploration_(std::move(explore)),
          cartographer_(std::move(cartographer)),
          config_(std::move(config)),
          core_(config_,
                carto_,
                cartographer_,
                exploration_,
                shutdown_,
                [this]() { return list_pbstreams(config_.map_save_directory); },
                [this](const std::string& name) {
                    return resolve_map_file(config_.map_save_directory, name);
                },
                [this](const std::string& stem) { return run_map_saver(stem); },
                [this]() { cancel_navigation(); },
                [this]() { return lookup_pose(); },
                []() { return ros::Time::now().toSec(); }) {
        status_pub_ = node_.advertise<std_msgs::String>("/runner/status", 1, true);
        mode_pub_ = node_.advertise<std_msgs::String>("/runner/mode", 1, true);
        cancel_pub_ = node_.advertise<actionlib_msgs::GoalID>("/move_base/cancel", 1);
        // rospy.Subscriber omits queue_size, which is unlimited. roscpp queue 0 is unsafe.
        command_sub_ = node_.subscribe("/runner/command", 1000, &RunnerManagerNode::on_command, this);
        loc_sub_ = node_.subscribe("/localization_status", 1000, &RunnerManagerNode::on_loc, this);
        map_sub_ = node_.subscribe("/Mapping_status", 1000, &RunnerManagerNode::on_map, this);
        nav_sub_ = node_.subscribe("/Nav_status", 1000, &RunnerManagerNode::on_nav, this);
        oob_sub_ = node_.subscribe("/monitor_map_boundary", 1000, &RunnerManagerNode::on_oob, this);
        score_sub_ = node_.subscribe("/matching_score", 1000, &RunnerManagerNode::on_score, this);
        core_.start();
        flush();
        ROS_INFO("RunnerNode initialised — listening on /runner/command. "
                 "Exploration uses one supervised process group. pkill is recorded only.");
    }

    void shutdown_hook() { core_.cleanup(); }

private:
    void on_command(const std_msgs::String::ConstPtr& msg) {
        const std::size_t before = core_.emissions().size();
        core_.command(msg->data);
        if (core_.emissions().size() == before) {
            ROS_WARN("[Runner] unknown command: '%s'", msg->data.c_str());
        }
        flush();
    }

    void on_loc(const std_msgs::String::ConstPtr& msg) {
        inputs_.localization = msg->data;
        core_.set_inputs(inputs_);
    }
    void on_map(const std_msgs::String::ConstPtr& msg) {
        inputs_.mapping = msg->data;
        core_.set_inputs(inputs_);
    }
    void on_nav(const std_msgs::String::ConstPtr& msg) {
        inputs_.navigation = msg->data;
        core_.set_inputs(inputs_);
    }
    void on_oob(const std_msgs::String::ConstPtr& msg) {
        inputs_.boundary = msg->data;
        core_.set_inputs(inputs_);
    }
    void on_score(const std_msgs::Float32::ConstPtr& msg) {
        inputs_.score = static_cast<double>(msg->data);
        core_.set_inputs(inputs_);
    }

    // Cancel any running move_base goal (an all-zero GoalID means "cancel
    // whatever is running"). Called on mode switches so the robot stops
    // navigating when it goes to mapping / localization / standby.
    void cancel_navigation() {
        actionlib_msgs::GoalID cancel;
        cancel_pub_.publish(cancel);
        ROS_INFO("[Runner] cancel navigation goal");
    }

    std::optional<runner::Pose> lookup_pose() {
        try {
            const auto transform = buffer_.lookupTransform(
                config_.map_frame, config_.base_frame, ros::Time(0),
                ros::Duration(config_.tf_timeout));
            runner::Pose pose;
            pose.x = transform.transform.translation.x;
            pose.y = transform.transform.translation.y;
            pose.z = transform.transform.translation.z;
            pose.qx = transform.transform.rotation.x;
            pose.qy = transform.transform.rotation.y;
            pose.qz = transform.transform.rotation.z;
            pose.qw = transform.transform.rotation.w;
            return pose;
        } catch (const tf2::TransformException& error) {
            ROS_WARN("[Runner] TF %s->%s lookup failed: %s", config_.map_frame.c_str(),
                     config_.base_frame.c_str(), error.what());
            return std::nullopt;
        }
    }

    void flush() {
        const auto& emissions = core_.emissions();
        for (std::size_t index = flushed_; index < emissions.size(); ++index) {
            if (emissions[index].has_mode) {
                std_msgs::String mode;
                mode.data = emissions[index].mode;
                mode_pub_.publish(mode);
            }
            if (emissions[index].has_status) {
                std_msgs::String status;
                status.data = emissions[index].status;
                status_pub_.publish(status);
            }
        }
        core_.clear_emissions();
        flushed_ = 0;
    }

    ros::NodeHandle node_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    RosCarto carto_;
    SupervisedExploration exploration_;
    SupervisedCartographer cartographer_;
    LoggingShutdown shutdown_;
    runner::RunnerConfig config_;
    runner::RunnerCore core_;
    runner::StatusInputs inputs_;
    ros::Publisher status_pub_;
    ros::Publisher mode_pub_;
    ros::Publisher cancel_pub_;
    ros::Subscriber command_sub_;
    ros::Subscriber loc_sub_;
    ros::Subscriber map_sub_;
    ros::Subscriber nav_sub_;
    ros::Subscriber oob_sub_;
    ros::Subscriber score_sub_;
    std::size_t flushed_ = 0;
};

std::vector<std::string> split_words(const std::string& text) {
    std::istringstream input(text);
    std::vector<std::string> parts;
    std::string part;
    while (input >> part) {
        parts.push_back(part);
    }
    return parts;
}

runner::SupervisorOptions resolve_exploration(const ros::NodeHandle& node) {
    runner::SupervisorOptions options;
    std::string executable;
    if (node.getParam("explore_executable", executable) && !executable.empty()) {
        options.argv.push_back(executable);
        std::string extra;
        if (node.getParam("explore_args", extra)) {
            const std::vector<std::string> parts = split_words(extra);
            options.argv.insert(options.argv.end(), parts.begin(), parts.end());
        }
    } else {
        options.argv = {"roslaunch", "explore_lite", "explore_navoa.launch"};
    }
    node.param("explore_stop_timeout", options.stop_timeout_sec, 3.0);
    options.log = [](runner::LogLevel level, const std::string& text) {
        if (level == runner::LogLevel::Error) {
            ROS_ERROR("%s", text.c_str());
        } else if (level == runner::LogLevel::Warn) {
            ROS_WARN("%s", text.c_str());
        } else {
            ROS_INFO("%s", text.c_str());
        }
        std::fprintf(stderr, "%s\n", text.c_str());
        std::fflush(stderr);
    };
    return options;
}

runner::SupervisorOptions resolve_cartographer(const ros::NodeHandle& node) {
    runner::SupervisorOptions options;
    // argv is set per-launch by SupervisedCartographer; only log + timeout here.
    node.param("cartographer_stop_timeout", options.stop_timeout_sec, 5.0);
    options.log = [](runner::LogLevel level, const std::string& text) {
        if (level == runner::LogLevel::Error) {
            ROS_ERROR("%s", text.c_str());
        } else if (level == runner::LogLevel::Warn) {
            ROS_WARN("%s", text.c_str());
        } else {
            ROS_INFO("%s", text.c_str());
        }
        std::fprintf(stderr, "%s\n", text.c_str());
        std::fflush(stderr);
    };
    return options;
}

void on_terminate(int) { ros::shutdown(); }

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "runner_manager");
    std::signal(SIGTERM, on_terminate);
    ros::NodeHandle private_node("~");
    runner::RunnerConfig config;
    std::string error;
    if (!resolve_config(private_node, config, error)) {
        ROS_FATAL("%s", error.c_str());
        return 1;
    }
    RunnerManagerNode node(config, resolve_exploration(private_node),
                           resolve_cartographer(private_node));
    ros::spin();
    node.shutdown_hook();
    return 0;
}
