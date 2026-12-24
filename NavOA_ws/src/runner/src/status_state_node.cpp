// roscpp node for script/status_state.py.
// Graph name is status_state. This process does not manage other nodes.

#include "status_logic.hpp"

#include <actionlib_msgs/GoalStatusArray.h>
#include <cartographer_ros_msgs/GetTrajectoryStates.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>

namespace {

bool read_param_text(const ros::NodeHandle& node, const std::string& key, std::string& text) {
    if (!node.hasParam(key)) {
        return false;
    }
    XmlRpc::XmlRpcValue value;
    node.getParam(key, value);
    switch (value.getType()) {
        case XmlRpc::XmlRpcValue::TypeString:
            text = static_cast<std::string>(value);
            return true;
        case XmlRpc::XmlRpcValue::TypeInt:
            text = std::to_string(static_cast<int>(value));
            return true;
        case XmlRpc::XmlRpcValue::TypeBoolean:
            text = static_cast<bool>(value) ? "True" : "False";
            return true;
        case XmlRpc::XmlRpcValue::TypeDouble: {
            std::ostringstream formatted;
            formatted.precision(16);
            formatted << static_cast<double>(value);
            text = formatted.str();
            return true;
        }
        default:
            text = "<unsupported>";
            return true;
    }
}

status_state::OverrideSource override_source(const ros::NodeHandle& node, const std::string& key) {
    status_state::OverrideSource source;
    if (read_param_text(node, key, source.ros_text)) {
        source.has_ros = true;
    }
    const std::string env_key = "STATUS_STATE_" + [&] {
        std::string upper = key;
        for (char& ch : upper) {
            if (ch >= 'a' && ch <= 'z') {
                ch = static_cast<char>(ch - 'a' + 'A');
            }
        }
        return upper;
    }();
    if (const char* env = std::getenv(env_key.c_str())) {
        source.has_env = true;
        source.env_text = env;
    }
    if (const char* config = std::getenv("STATUS_STATE_CONFIG")) {
        source.config_path = config;
    }
    return source;
}

void apply_override(const ros::NodeHandle& node,
                     const std::string& key,
                     const std::unordered_set<std::string>& valid,
                     const std::function<void(std::optional<std::string>)>& set_override) {
    const status_state::OverrideResolution resolved =
        status_state::resolve_override(key, valid, override_source(node, key));
    for (const std::string& warning : resolved.warnings) {
        ROS_WARN("%s", warning.c_str());
    }
    set_override(resolved.value);
}

class StatusStateNode {
public:
    StatusStateNode()
        : private_node_("~"), listener_(buffer_) {
        double rate = 1.0;
        private_node_.param("rate", rate, 1.0);
        rate_hz_ = status_state::clamp_rate_hz(rate);

        status_state::StatusConfig config;
        private_node_.param("score_ok", config.score_ok, 0.7);
        private_node_.param("score_warn", config.score_warn, 0.3);
        private_node_.param("score_timeout", config.score_timeout, 5.0);
        private_node_.param("nav_idle_timeout", config.nav_idle_timeout, 2.0);
        private_node_.param("warn_distance_m", config.warn_distance_m, 0.5);
        private_node_.param("exit_hysteresis_m", config.exit_hysteresis_m, 0.1);
        private_node_.param("treat_unknown_as_oob", config.treat_unknown_as_oob, true);
        private_node_.param("use_tight_bbox", config.use_tight_bbox, true);
        private_node_.param("map_settle_time_s", config.map_settle_time_s, 3.0);
        private_node_.param("oob_wall_threshold", config.oob_wall_threshold, 90);
        private_node_.param("robot_frame", robot_frame_, std::string("base_link"));
        private_node_.param("map_frame", map_frame_, std::string("map"));
        private_node_.param("map_topic", map_topic_, std::string("/map"));
        core_ = status_state::StatusCore(config);

        apply_override(private_node_, "localization", status_state::valid_localization(),
                       [this](std::optional<std::string> value) {
                           core_.set_localization_override(std::move(value));
                       });
        apply_override(private_node_, "mapping", status_state::valid_mapping(),
                       [this](std::optional<std::string> value) {
                           core_.set_mapping_override(std::move(value));
                       });
        apply_override(private_node_, "nav", status_state::valid_navigation(),
                       [this](std::optional<std::string> value) {
                           core_.set_navigation_override(std::move(value));
                       });

        localization_pub_ = node_.advertise<std_msgs::String>("/localization_status", 5, true);
        mapping_pub_ = node_.advertise<std_msgs::String>("/Mapping_status", 5, true);
        navigation_pub_ = node_.advertise<std_msgs::String>("/Nav_status", 5, true);
        boundary_pub_ = node_.advertise<std_msgs::String>("/monitor_map_boundary", 5, true);

        score_sub_ = node_.subscribe("/matching_score", 5, &StatusStateNode::on_score, this);
        map_control_sub_ = node_.subscribe("/app/map_status", 5, &StatusStateNode::on_map_control, this);
        goal_sub_ = node_.subscribe("/move_base/status", 5, &StatusStateNode::on_goal, this);
        command_sub_ = node_.subscribe("/NavOA_cmd_vel", 5, &StatusStateNode::on_twist, this);
        map_sub_ = node_.subscribe(map_topic_, 1, &StatusStateNode::on_map, this);

        ROS_INFO("StatusStateNode initialised — rate=%.1f Hz, score_ok=%.2f, score_warn=%.2f",
                 rate_hz_, config.score_ok, config.score_warn);
    }

    void run() {
        const double period = 1.0 / rate_hz_;
        while (ros::ok()) {
            try {
                publish_string(localization_pub_, "/localization_status",
                               core_.derive_localization(ros::Time::now().toSec()),
                               previous_localization_);
                publish_string(mapping_pub_, "/Mapping_status",
                               core_.derive_mapping([this] { return query_trajectories(); }),
                               previous_mapping_);
                publish_string(navigation_pub_, "/Nav_status",
                               core_.derive_navigation(ros::Time::now().toSec()),
                               previous_navigation_);
                if (const auto boundary = core_.step_boundary(
                        ros::Time::now().toSec(),
                        [this](double& x, double& y) { return lookup_robot(x, y); })) {
                    publish_string(boundary_pub_, "/monitor_map_boundary", *boundary, previous_boundary_);
                }
            } catch (const std::exception& error) {
                ROS_ERROR("Unexpected error in status loop: %s", error.what());
            }
            sleep_with_callbacks(period);
        }
        ROS_INFO("StatusStateNode shutting down.");
    }

private:
    void publish_string(ros::Publisher& publisher,
                        const std::string& topic,
                        const std::string& value,
                        std::optional<std::string>& previous) {
        std_msgs::String message;
        message.data = value;
        publisher.publish(message);
        if (!previous.has_value()) {
            ROS_INFO("[%s] initial status → %s", topic.c_str(), value.c_str());
        } else if (*previous != value) {
            ROS_INFO("[%s] status changed: %s → %s", topic.c_str(), previous->c_str(), value.c_str());
        }
        previous = value;
    }

    void sleep_with_callbacks(double period_sec) {
        const ros::Time end = ros::Time::now() + ros::Duration(period_sec);
        while (ros::ok() && ros::Time::now() < end) {
            ros::spinOnce();
            const double remaining = (end - ros::Time::now()).toSec();
            if (remaining <= 0.0) {
                break;
            }
            ros::Duration(std::min(0.01, remaining)).sleep();
        }
    }

    void on_score(const std_msgs::Float32::ConstPtr& message) {
        core_.on_score(message->data, ros::Time::now().toSec());
    }

    void on_map_control(const std_msgs::String::ConstPtr& message) {
        core_.on_map_control(message->data);
    }

    void on_goal(const actionlib_msgs::GoalStatusArray::ConstPtr& message) {
        if (message->status_list.empty()) {
            core_.on_goal_status(std::nullopt);
            return;
        }
        core_.on_goal_status(message->status_list.back().status);
    }

    void on_twist(const geometry_msgs::Twist::ConstPtr& message) {
        core_.on_twist(message->linear.x, message->linear.y, message->angular.z,
                       ros::Time::now().toSec());
    }

    void on_map(const nav_msgs::OccupancyGrid::ConstPtr& message) {
        const int cells = static_cast<int>(message->info.width) * static_cast<int>(message->info.height);
        if (cells < 0 || message->data.size() != static_cast<std::size_t>(cells)) {
            ROS_ERROR("Ignoring /map whose data length does not match width*height");
            return;
        }
        status_state::MapGrid map;
        map.frame_id = message->header.frame_id;
        map.resolution = message->info.resolution;
        map.width = static_cast<int>(message->info.width);
        map.height = static_cast<int>(message->info.height);
        map.x0 = message->info.origin.position.x;
        map.y0 = message->info.origin.position.y;
        map.data.assign(message->data.begin(), message->data.end());
        if (core_.on_map(map, ros::Time::now().toSec())) {
            ROS_WARN("Map switch detected: %dx%d, res=%.3f. Suppressing boundary alerts for %.1f s.",
                     map.width, map.height, map.resolution, core_.config().map_settle_time_s);
        }
    }

    std::optional<std::vector<int>> query_trajectories() {
        if (!ros::service::waitForService("/get_trajectory_states", ros::Duration(0.5))) {
            if (!trajectory_timeout_announced_) {
                ROS_INFO("Trajectory states service not available (expected in pure-localization mode).");
                trajectory_timeout_announced_ = true;
            }
            return std::nullopt;
        }
        ros::ServiceClient client =
            node_.serviceClient<cartographer_ros_msgs::GetTrajectoryStates>("/get_trajectory_states");
        cartographer_ros_msgs::GetTrajectoryStates service;
        if (!client.call(service)) {
            ROS_ERROR_THROTTLE(30.0, "Failed to call /get_trajectory_states");
            return std::nullopt;
        }
        std::vector<int> states;
        states.reserve(service.response.trajectory_states.trajectory_state.size());
        for (const uint8_t state : service.response.trajectory_states.trajectory_state) {
            states.push_back(static_cast<int>(state));
        }
        return states;
    }

    bool lookup_robot(double& x, double& y) {
        try {
            const auto transform = buffer_.lookupTransform(
                map_frame_, robot_frame_, ros::Time(0), ros::Duration(0.5));
            x = transform.transform.translation.x;
            y = transform.transform.translation.y;
            return true;
        } catch (const tf2::TransformException& error) {
            ROS_DEBUG_THROTTLE(5.0, "TF lookup failed for boundary check: %s", error.what());
            return false;
        }
    }

    ros::NodeHandle node_;
    ros::NodeHandle private_node_;
    status_state::StatusCore core_;
    double rate_hz_ = 1.0;
    std::string robot_frame_ = "base_link";
    std::string map_frame_ = "map";
    std::string map_topic_ = "/map";
    bool trajectory_timeout_announced_ = false;

    ros::Publisher localization_pub_;
    ros::Publisher mapping_pub_;
    ros::Publisher navigation_pub_;
    ros::Publisher boundary_pub_;
    ros::Subscriber score_sub_;
    ros::Subscriber map_control_sub_;
    ros::Subscriber goal_sub_;
    ros::Subscriber command_sub_;
    ros::Subscriber map_sub_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

    std::optional<std::string> previous_localization_;
    std::optional<std::string> previous_mapping_;
    std::optional<std::string> previous_navigation_;
    std::optional<std::string> previous_boundary_;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "status_state");
    try {
        StatusStateNode node;
        node.run();
    } catch (const std::exception& error) {
        ROS_ERROR("StatusStateNode failed during startup: %s", error.what());
        return 1;
    }
    return 0;
}
