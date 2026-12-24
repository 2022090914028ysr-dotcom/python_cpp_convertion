// Behavior matches scripts/goal_publisher_node.py.
// Preserved quirks: map origin orientation is ignored; a timeout republish
// uses yaw 0; a timeout skip does not reset the timer, so later goals are
// skipped on the following cycles; once still repeats the current goal on
// the interval until arrival.

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

struct Goal {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct BBox {
    bool active = false;
    double xmin = 0.0;
    double xmax = 0.0;
    double ymin = 0.0;
    double ymax = 0.0;
};

std::string trim_copy(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return text.substr(begin, end - begin);
}

std::string strip_comment(const std::string& text) {
    bool flow = false;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '"' || text[i] == '\'') {
            flow = !flow;
        } else if (text[i] == '#' && !flow) {
            return text.substr(0, i);
        }
    }
    return text;
}

bool as_double(const XmlRpc::XmlRpcValue& value, double* out) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        *out = static_cast<double>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        *out = static_cast<int>(value);
        return true;
    }
    return false;
}

std::string format_item(const XmlRpc::XmlRpcValue& item) {
    if (item.getType() == XmlRpc::XmlRpcValue::TypeString) {
        return static_cast<std::string>(item);
    }
    if (item.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        return std::to_string(static_cast<int>(item));
    }
    if (item.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        std::ostringstream text;
        text << static_cast<double>(item);
        return text.str();
    }
    return "<unsupported>";
}

bool append_goal(std::vector<Goal>* goals, double x, double y, double yaw) {
    goals->push_back(Goal{x, y, yaw});
    return true;
}

void normalize_goals(const XmlRpc::XmlRpcValue& raw, std::vector<Goal>* goals) {
    if (raw.getType() == XmlRpc::XmlRpcValue::TypeInvalid) {
        return;
    }
    if (raw.getType() == XmlRpc::XmlRpcValue::TypeString) {
        const std::string text = static_cast<std::string>(raw);
        for (char ch : text) {
            ROS_WARN("[goal_publisher] Unsupported goal format: %c", ch);
        }
        return;
    }
    if (raw.getType() == XmlRpc::XmlRpcValue::TypeStruct) {
        for (XmlRpc::XmlRpcValue::const_iterator it = raw.begin(); it != raw.end(); ++it) {
            ROS_WARN("[goal_publisher] Unsupported goal format: %s", it->first.c_str());
        }
        return;
    }
    if (raw.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_WARN("[goal_publisher] Unsupported goal format: %s", format_item(raw).c_str());
        return;
    }
    for (int i = 0; i < raw.size(); ++i) {
        const XmlRpc::XmlRpcValue& item = raw[i];
        if (item.getType() == XmlRpc::XmlRpcValue::TypeStruct) {
            double x = 0.0;
            double y = 0.0;
            double yaw = 0.0;
            bool ok = true;
            if (item.hasMember("x")) {
                ok = as_double(item["x"], &x);
            }
            if (ok && item.hasMember("y")) {
                ok = as_double(item["y"], &y);
            }
            if (ok && item.hasMember("yaw")) {
                ok = as_double(item["yaw"], &yaw);
            }
            if (!ok) {
                throw std::runtime_error("goal number is not float-convertible");
            }
            append_goal(goals, x, y, yaw);
            continue;
        }
        if (item.getType() == XmlRpc::XmlRpcValue::TypeArray && item.size() >= 2) {
            double x = 0.0;
            double y = 0.0;
            double yaw = 0.0;
            if (!as_double(item[0], &x) || !as_double(item[1], &y)) {
                throw std::runtime_error("goal number is not float-convertible");
            }
            if (item.size() >= 3 && !as_double(item[2], &yaw)) {
                throw std::runtime_error("goal number is not float-convertible");
            }
            append_goal(goals, x, y, yaw);
            continue;
        }
        ROS_WARN("[goal_publisher] Unsupported goal format: %s", format_item(item).c_str());
    }
}

bool parse_numbers(const std::string& text, std::vector<double>* values) {
    std::stringstream stream(text);
    std::string token;
    while (std::getline(stream, token, ',')) {
        token = trim_copy(token);
        if (token.empty()) {
            continue;
        }
        char* end = nullptr;
        const double value = std::strtod(token.c_str(), &end);
        if (end == token.c_str() || *end != '\0') {
            return false;
        }
        values->push_back(value);
    }
    return !values->empty();
}

bool parse_yaml_item(const std::string& item, Goal* goal) {
    const std::string text = trim_copy(item);
    if (text.size() >= 2 && text.front() == '[' && text.back() == ']') {
        std::vector<double> values;
        if (!parse_numbers(text.substr(1, text.size() - 2), &values) || values.size() < 2) {
            return false;
        }
        goal->x = values[0];
        goal->y = values[1];
        goal->yaw = values.size() >= 3 ? values[2] : 0.0;
        return true;
    }
    if (text.size() >= 2 && text.front() == '{' && text.back() == '}') {
        std::vector<double> unused;
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        bool saw_x = false;
        bool saw_y = false;
        std::stringstream stream(text.substr(1, text.size() - 2));
        std::string token;
        while (std::getline(stream, token, ',')) {
            const std::string::size_type colon = token.find(':');
            if (colon == std::string::npos) {
                return false;
            }
            const std::string key = trim_copy(token.substr(0, colon));
            const std::string raw = trim_copy(token.substr(colon + 1));
            char* end = nullptr;
            const double value = std::strtod(raw.c_str(), &end);
            if (end == raw.c_str() || *end != '\0') {
                return false;
            }
            if (key == "x") {
                x = value;
                saw_x = true;
            } else if (key == "y") {
                y = value;
                saw_y = true;
            } else if (key == "yaw") {
                yaw = value;
            }
        }
        if (!saw_x || !saw_y) {
            return false;
        }
        goal->x = x;
        goal->y = y;
        goal->yaw = yaw;
        (void)unused;
        return true;
    }
    return false;
}

std::vector<Goal> load_goals_from_yaml(const std::string& path) {
    std::vector<Goal> goals;
    if (path.empty()) {
        return goals;
    }
    std::ifstream input(path.c_str());
    if (!input) {
        ROS_ERROR("[goal_publisher] Failed to read YAML '%s': [Errno 2] No such file or directory: '%s'",
                  path.c_str(), path.c_str());
        return goals;
    }
    std::string line;
    bool saw_item = false;
    while (std::getline(input, line)) {
        line = trim_copy(strip_comment(line));
        if (line.empty() || line == "goals:") {
            continue;
        }
        if (line.compare(0, 2, "- ") == 0 || line == "-") {
            saw_item = true;
            const std::string item = line == "-" ? "" : trim_copy(line.substr(2));
            Goal goal;
            if (!parse_yaml_item(item, &goal)) {
                ROS_WARN("[goal_publisher] Unsupported goal format: %s", item.c_str());
                continue;
            }
            goals.push_back(goal);
        }
    }
    if (!saw_item && goals.empty()) {
        ROS_ERROR("[goal_publisher] Failed to read YAML '%s': yaml parse error", path.c_str());
    }
    return goals;
}

BBox load_bbox(const XmlRpc::XmlRpcValue& raw) {
    BBox bbox;
    if (raw.getType() == XmlRpc::XmlRpcValue::TypeString) {
        const std::string text = static_cast<std::string>(raw);
        if (text.size() < 4) {
            return bbox;
        }
        throw std::runtime_error("area_bbox string cannot be unpacked");
    }
    if (raw.getType() != XmlRpc::XmlRpcValue::TypeArray || raw.size() < 4) {
        return bbox;
    }
    double values[4];
    for (int i = 0; i < 4; ++i) {
        if (!as_double(raw[i], &values[i])) {
            throw std::runtime_error("area_bbox value is not float-convertible");
        }
    }
    bbox.active = true;
    bbox.xmin = values[0];
    bbox.xmax = values[1];
    bbox.ymin = values[2];
    bbox.ymax = values[3];
    return bbox;
}

geometry_msgs::PoseStamped make_pose(const std::string& frame_id, double x, double y, double yaw) {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = frame_id;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;
    const double half = 0.5 * yaw;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = std::sin(half);
    pose.pose.orientation.w = std::cos(half);
    return pose;
}

class MapCache {
public:
    void cb(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        map_ = msg;
    }

    bool ready() const {
        return static_cast<bool>(map_);
    }

    std::pair<double, double> cell_world_xy(int cx, int cy) const {
        const auto& info = map_->info;
        const double x = info.origin.position.x + (static_cast<double>(cx) + 0.5) * info.resolution;
        const double y = info.origin.position.y + (static_cast<double>(cy) + 0.5) * info.resolution;
        return std::make_pair(x, y);
    }

    std::vector<std::pair<int, int>> frontier_free_cells() const {
        const auto& info = map_->info;
        const int w = static_cast<int>(info.width);
        const int h = static_cast<int>(info.height);
        const auto& data = map_->data;
        std::vector<std::pair<int, int>> cells;
        if (w <= 0 || h <= 0 || static_cast<int>(data.size()) < w * h) {
            return cells;
        }
        auto val = [&](int ix, int iy) {
            if (ix < 0 || iy < 0 || ix >= w || iy >= h) {
                return 100;
            }
            return static_cast<int>(data[iy * w + ix]);
        };
        for (int cy = 0; cy < h; ++cy) {
            const int row_off = cy * w;
            for (int cx = 0; cx < w; ++cx) {
                if (static_cast<int>(data[row_off + cx]) != 0) {
                    continue;
                }
                if (val(cx - 1, cy) == -1 || val(cx + 1, cy) == -1 ||
                    val(cx, cy - 1) == -1 || val(cx, cy + 1) == -1) {
                    cells.emplace_back(cx, cy);
                }
            }
        }
        return cells;
    }

    std::vector<std::pair<int, int>> filter_bbox(
        const std::vector<std::pair<int, int>>& cells, const BBox& bbox) const {
        if (cells.empty() || !bbox.active) {
            return cells;
        }
        std::vector<std::pair<int, int>> out;
        for (const auto& cell : cells) {
            const std::pair<double, double> xy = cell_world_xy(cell.first, cell.second);
            if (xy.first >= bbox.xmin && xy.first <= bbox.xmax &&
                xy.second >= bbox.ymin && xy.second <= bbox.ymax) {
                out.push_back(cell);
            }
        }
        return out;
    }

private:
    nav_msgs::OccupancyGrid::ConstPtr map_;
};

std::string py_number(double value) {
    std::ostringstream text;
    text.setf(std::ios::fmtflags(0), std::ios::floatfield);
    text.precision(12);
    text << value;
    return text.str();
}

}  // namespace

volatile std::sig_atomic_t g_stop = 0;

void on_stop(int) {
    g_stop = 1;
}

int main(int argc, char** argv) {
    // The default roscpp SIGINT handler shuts rosconsole down before main
    // resumes. Python still emits the map-wait error from that path.
    ros::init(argc, argv, "goal_publisher", ros::init_options::NoSigintHandler);
    std::signal(SIGINT, on_stop);
    std::signal(SIGTERM, on_stop);
    ros::NodeHandle private_nh("~");

    std::string target_topic = "/move_base_simple/goal";
    std::string frame_id = "map";
    double interval_sec = 5.0;
    bool repeat = false;
    bool once = false;
    std::string mode = "list";
    std::string map_topic = "/map";
    int sample_count = 5;
    double arrival_tolerance = 0.3;
    double timeout_sec = 30.0;
    bool republish_on_timeout = true;
    std::string base_frame = "base_link";
    std::string yaml_path;
    private_nh.param("target_topic", target_topic, target_topic);
    private_nh.param("frame_id", frame_id, frame_id);
    private_nh.param("interval_sec", interval_sec, interval_sec);
    private_nh.param("repeat", repeat, repeat);
    private_nh.param("once", once, once);
    private_nh.param("mode", mode, mode);
    private_nh.param("map_topic", map_topic, map_topic);
    private_nh.param("sample_count", sample_count, sample_count);
    private_nh.param("arrival_tolerance", arrival_tolerance, arrival_tolerance);
    private_nh.param("timeout_sec", timeout_sec, timeout_sec);
    private_nh.param("republish_on_timeout", republish_on_timeout, republish_on_timeout);
    private_nh.param("base_frame", base_frame, base_frame);
    private_nh.param("goal_list_yaml", yaml_path, std::string(""));
    for (char& ch : mode) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch - 'A' + 'a');
        }
    }

    BBox bbox;
    XmlRpc::XmlRpcValue bbox_raw;
    if (private_nh.getParam("area_bbox", bbox_raw)) {
        try {
            bbox = load_bbox(bbox_raw);
        } catch (const std::exception& error) {
            ROS_ERROR("[goal_publisher] area_bbox: %s", error.what());
            return 1;
        }
    }

    std::vector<Goal> goals;
    try {
        if (mode == "list") {
            XmlRpc::XmlRpcValue goals_raw;
            if (private_nh.getParam("goals", goals_raw)) {
                normalize_goals(goals_raw, &goals);
            }
            if (goals.empty()) {
                const std::vector<Goal> loaded = load_goals_from_yaml(yaml_path);
                goals.insert(goals.end(), loaded.begin(), loaded.end());
            }
        } else {
            MapCache cache;
            ros::NodeHandle nh;
            ros::Subscriber map_sub = nh.subscribe(map_topic, 1, &MapCache::cb, &cache);
            ROS_INFO("[goal_publisher] Waiting for map on '%s' to sample goals...", map_topic.c_str());
            ros::Rate rate_wait(10);
            while (ros::ok() && !g_stop && !cache.ready()) {
                ros::spinOnce();
                rate_wait.sleep();
            }
            if (!cache.ready()) {
                ROS_ERROR("[goal_publisher] Map not received; cannot sample goals.");
                return 0;
            }
            std::vector<std::pair<int, int>> frontier = cache.frontier_free_cells();
            frontier = cache.filter_bbox(frontier, bbox);
            if (frontier.empty()) {
                ROS_WARN("[goal_publisher] No frontier cells found (check map and bbox).");
            } else {
                std::random_device random_device;
                std::mt19937 generator(random_device());
                std::shuffle(frontier.begin(), frontier.end(), generator);
                const int take = std::min(static_cast<int>(frontier.size()), std::max(1, sample_count));
                for (int i = 0; i < take; ++i) {
                    const std::pair<double, double> xy = cache.cell_world_xy(frontier[i].first, frontier[i].second);
                    goals.push_back(Goal{xy.first, xy.second, 0.0});
                }
            }
        }
    } catch (const std::exception& error) {
        ROS_ERROR("[goal_publisher] %s", error.what());
        return 1;
    }

    if (goals.empty()) {
        ROS_ERROR("[goal_publisher] No goals provided via ~goals or ~goal_list_yaml");
        return 0;
    }

    ros::NodeHandle nh;
    ros::Publisher pub = nh.advertise<geometry_msgs::PoseStamped>(target_topic, 10);
    ros::Duration(0.5).sleep();

    int idx = 0;
    ros::Rate rate(10);
    ros::Time last_sent(0);
    bool sent_once = false;
    bool have_goal_sent_time = false;
    ros::Time goal_sent_time;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;

    ROS_INFO("[goal_publisher] Publishing to '%s' with frame_id '%s'", target_topic.c_str(), frame_id.c_str());
    ROS_INFO("[goal_publisher] Loaded %d goals (mode=%s)", static_cast<int>(goals.size()), mode.c_str());

    while (ros::ok() && !g_stop) {
        const ros::Time now = ros::Time::now();
        if ((now - last_sent).toSec() >= interval_sec) {
            const Goal& goal = goals[idx];
            pub.publish(make_pose(frame_id, goal.x, goal.y, goal.yaw));
            ROS_INFO("[goal_publisher] Sent goal #%d: x=%.3f, y=%.3f, yaw=%.3f",
                     idx + 1, goal.x, goal.y, goal.yaw);
            last_sent = now;
            goal_sent_time = now;
            have_goal_sent_time = true;
            if (once) {
                sent_once = true;
            }
        }

        try {
            if (!tf_buffer) {
                tf_buffer.reset(new tf2_ros::Buffer());
                tf_listener.reset(new tf2_ros::TransformListener(*tf_buffer));
            }
            const geometry_msgs::TransformStamped transform = tf_buffer->lookupTransform(
                frame_id, base_frame, ros::Time(0), ros::Duration(0.2));
            const double rx = transform.transform.translation.x;
            const double ry = transform.transform.translation.y;
            const double gx = goals[idx].x;
            const double gy = goals[idx].y;
            const double dist = std::hypot(rx - gx, ry - gy);
            if (dist <= arrival_tolerance) {
                ROS_INFO("[goal_publisher] Arrived at goal #%d (dist=%.2f <= %s)",
                         idx + 1, dist, py_number(arrival_tolerance).c_str());
                if (sent_once) {
                    break;
                }
                idx += 1;
                if (idx >= static_cast<int>(goals.size())) {
                    if (repeat) {
                        idx = 0;
                    } else {
                        ROS_INFO("[goal_publisher] All goals completed; exiting.");
                        break;
                    }
                }
            } else if (have_goal_sent_time && (now - goal_sent_time).toSec() >= timeout_sec) {
                if (republish_on_timeout) {
                    pub.publish(make_pose(frame_id, gx, gy, 0.0));
                    goal_sent_time = now;
                    ROS_WARN("[goal_publisher] Timeout at goal #%d; re-published.", idx + 1);
                } else {
                    ROS_WARN("[goal_publisher] Timeout at goal #%d; skipping to next.", idx + 1);
                    idx += 1;
                    if (idx >= static_cast<int>(goals.size())) {
                        if (repeat) {
                            idx = 0;
                        } else {
                            ROS_INFO("[goal_publisher] All goals attempted; exiting.");
                            break;
                        }
                    }
                }
            }
        } catch (const tf2::TransformException&) {
        }
        ros::spinOnce();
        rate.sleep();
    }

    if (sent_once) {
        ROS_INFO("[goal_publisher] Single goal sent; exiting.");
    }
    return 0;
}
