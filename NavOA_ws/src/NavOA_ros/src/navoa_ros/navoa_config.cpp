/*
Planner configuration in the production override order. GPL-3.0-or-later.
*/
#include "navoa_config.hpp"

#include <cctype>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace navoa {
namespace config {
namespace {

struct Node {
    enum class Kind { Missing, Scalar, Map, List };
    Kind kind = Kind::Missing;
    std::string scalar;
    std::map<std::string, Node> map;
    std::vector<Node> list;
};

struct RawLine {
    int indent = 0;
    std::string key;
    std::string value;
    bool has_value = false;
};

std::string strip_comment(const std::string& line) {
    bool quoted = false;
    char quote = 0;
    for (size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (quoted) {
            if (c == quote) quoted = false;
        } else if (c == '\'' || c == '"') {
            quoted = true;
            quote = c;
        } else if (c == '#') {
            return line.substr(0, i);
        }
    }
    return line;
}

std::string trim(const std::string& text) {
    size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) ++begin;
    size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) --end;
    return text.substr(begin, end - begin);
}

std::string unquote(std::string text) {
    text = trim(text);
    if (text.size() >= 2 && ((text.front() == '\'' && text.back() == '\'') || (text.front() == '"' && text.back() == '"'))) {
        return text.substr(1, text.size() - 2);
    }
    return text;
}

Node parse_list(const std::string& text) {
    Node node;
    node.kind = Node::Kind::List;
    const std::string body = trim(text.substr(1, text.size() - 2));
    if (body.empty()) return node;
    std::stringstream stream(body);
    std::string item;
    while (std::getline(stream, item, ',')) {
        Node value;
        value.kind = Node::Kind::Scalar;
        value.scalar = unquote(item);
        node.list.push_back(value);
    }
    return node;
}

Node parse_block(const std::vector<RawLine>& lines, size_t& index, int indent) {
    Node node;
    node.kind = Node::Kind::Map;
    while (index < lines.size()) {
        if (lines[index].indent < indent) break;
        if (lines[index].indent > indent) {
            throw std::runtime_error("yaml indent jumped");
        }
        const RawLine line = lines[index++];
        Node child;
        if (!line.has_value) {
            child = parse_block(lines, index, indent + 2);
        } else if (!line.value.empty() && line.value.front() == '[') {
            child = parse_list(line.value);
        } else {
            child.kind = Node::Kind::Scalar;
            child.scalar = unquote(line.value);
        }
        node.map.emplace(line.key, std::move(child));
    }
    return node;
}

Node parse_yaml(const std::string& text) {
    std::vector<RawLine> lines;
    std::stringstream stream(text);
    std::string raw;
    while (std::getline(stream, raw)) {
        if (!raw.empty() && raw.back() == '\r') raw.pop_back();
        const std::string stripped = strip_comment(raw);
        if (trim(stripped).empty()) continue;
        int indent = 0;
        while (indent < static_cast<int>(stripped.size()) && stripped[static_cast<size_t>(indent)] == ' ') ++indent;
        if (stripped.find('\t') != std::string::npos) throw std::runtime_error("yaml tab indent");
        const std::string body = trim(stripped);
        const size_t colon = body.find(':');
        if (colon == std::string::npos) throw std::runtime_error("yaml missing colon");
        RawLine line;
        line.indent = indent;
        line.key = trim(body.substr(0, colon));
        line.value = trim(body.substr(colon + 1));
        line.has_value = !line.value.empty();
        lines.push_back(line);
    }
    size_t index = 0;
    return parse_block(lines, index, 0);
}

const Node* child(const Node& node, const std::string& key) {
    const auto found = node.map.find(key);
    if (found == node.map.end()) return nullptr;
    return &found->second;
}

double number_or(const Node& node, const std::string& key, double fallback, bool* present = nullptr) {
    const Node* value = child(node, key);
    if (present != nullptr) *present = value != nullptr && value->kind == Node::Kind::Scalar;
    if (value == nullptr || value->kind != Node::Kind::Scalar) return fallback;
    return std::stod(value->scalar);
}

int int_or(const Node& node, const std::string& key, int fallback) {
    return static_cast<int>(std::lround(number_or(node, key, fallback)));
}

bool bool_or(const Node& node, const std::string& key, bool fallback) {
    const Node* value = child(node, key);
    if (value == nullptr || value->kind != Node::Kind::Scalar) return fallback;
    const std::string text = value->scalar;
    if (text == "true" || text == "True") return true;
    if (text == "false" || text == "False") return false;
    throw std::runtime_error("yaml bool " + key);
}

std::string text_or(const Node& node, const std::string& key, const std::string& fallback) {
    const Node* value = child(node, key);
    if (value == nullptr || value->kind != Node::Kind::Scalar) return fallback;
    if (value->scalar == "None" || value->scalar == "null" || value->scalar == "~") return fallback;
    return value->scalar;
}

void rectangle(double length, double width, std::vector<float>* G, std::vector<float>* h) {
    const double start_x = -length / 2.0;
    const double start_y = -width / 2.0;
    const double vertex[4][2] = {
        {start_x, start_y},
        {start_x + length, start_y},
        {start_x + length, start_y + width},
        {start_x, start_y + width},
    };
    G->assign(8, 0.f);
    h->assign(4, 0.f);
    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        const double pre_x = vertex[i][0];
        const double pre_y = vertex[i][1];
        const double next_x = vertex[next][0];
        const double next_y = vertex[next][1];
        const double a = next_y - pre_y;
        const double b = -(next_x - pre_x);
        const double c = a * pre_x + b * pre_y;
        (*G)[static_cast<size_t>(i) * 2] = static_cast<float>(a);
        (*G)[static_cast<size_t>(i) * 2 + 1] = static_cast<float>(b);
        (*h)[static_cast<size_t>(i)] = static_cast<float>(c);
    }
}

double clamp_speed(double speed) {
    if (speed < kRefSpeedMin) return kRefSpeedMin;
    if (speed > kRefSpeedMax) return kRefSpeedMax;
    return speed;
}

}  // namespace

ResolveResult resolve_yaml(const std::string& yaml_text, const Overlay& overlay) {
    ResolveResult result;
    if (!overlay.use_rknn) {
        result.error = "use_rknn_false";
        return result;
    }
    if (overlay.dune_rknn.empty()) {
        result.error = "dune_rknn_missing";
        return result;
    }
    try {
        const Node root = parse_yaml(yaml_text);
        const Node* robot = child(root, "robot");
        const Node* ipath = child(root, "ipath");
        const Node* adjust = child(root, "adjust");
        if (robot == nullptr || ipath == nullptr || adjust == nullptr) {
            result.error = "yaml_invalid";
            return result;
        }
        PlanConfig plan;
        plan.horizon = int_or(root, "receding", 10);
        plan.dt = number_or(root, "step_time", 0.1);
        plan.collision_threshold = number_or(root, "collision_threshold", 0.1);
        const double yaml_ref_speed = number_or(root, "ref_speed", 4.0);
        if (!std::isfinite(yaml_ref_speed)) {
            result.error = "yaml_invalid";
            return result;
        }
        plan.kinematics = text_or(*robot, "kinematics", "");
        if (plan.kinematics != "diff") {
            result.error = "unsupported_kinematics";
            return result;
        }
        const Node* speed = child(*robot, "max_speed");
        const Node* acce = child(*robot, "max_acce");
        if (speed == nullptr || speed->kind != Node::Kind::List || speed->list.size() != 2 ||
            acce == nullptr || acce->kind != Node::Kind::List || acce->list.size() != 2) {
            result.error = "yaml_invalid";
            return result;
        }
        plan.max_speed[0] = std::stod(speed->list[0].scalar);
        plan.max_speed[1] = std::stod(speed->list[1].scalar);
        plan.max_acce[0] = std::stod(acce->list[0].scalar);
        plan.max_acce[1] = std::stod(acce->list[1].scalar);
        plan.acce_bound[0] = plan.max_acce[0] * plan.dt;
        plan.acce_bound[1] = plan.max_acce[1] * plan.dt;
        plan.length = number_or(*robot, "length", 0.0);
        plan.width = number_or(*robot, "width", 0.0);
        plan.interval = number_or(*ipath, "interval", 0.09);
        plan.curve_style = text_or(*ipath, "curve_style", "line");
        if (plan.curve_style != "line") {
            result.error = "unsupported_curve";
            return result;
        }
        const Node* waypoints = child(*ipath, "waypoints");
        if (waypoints != nullptr && waypoints->kind == Node::Kind::List && !waypoints->list.empty()) {
            result.error = "yaml_waypoints_unsupported";
            return result;
        }
        plan.loop = bool_or(*ipath, "loop", false);
        plan.arrive_threshold = number_or(*ipath, "arrive_threshold", 0.3);
        plan.close_threshold = number_or(*ipath, "close_threshold", 0.1);
        plan.arrive_index_threshold = int_or(*ipath, "arrive_index_threshold", 3);
        plan.ind_range = int_or(*ipath, "ind_range", 30);
        plan.max_tracking_distance = number_or(*ipath, "max_tracking_distance", 1.0);
        /* YAML pan is replaced by the ROS dictionary, so PAN constructor defaults remain. */
        plan.iter_num = 2;
        plan.dune_max_num = 100;
        plan.nrmp_max_num = 10;
        plan.iter_threshold = 0.1;
        plan.q_s = number_or(*adjust, "q_s", 1.0);
        plan.p_u = number_or(*adjust, "p_u", 1.0);
        plan.eta = number_or(*adjust, "eta", 10.0);
        plan.d_max = number_or(*adjust, "d_max", 1.0);
        plan.d_min = number_or(*adjust, "d_min", 0.1);
        plan.ro_obs = number_or(*adjust, "ro_obs", 400.0);
        plan.bk = number_or(*adjust, "bk", 0.1);
        rectangle(plan.length, plan.width, &plan.G, &plan.h);
        plan.model_path = overlay.dune_rknn;
        /* dynamic_reconfigure copies ~ref_speed when present and otherwise keeps 0.1. */
        const double selected = overlay.has_ref_speed ? overlay.ref_speed : kRefSpeedDefault;
        plan.ref_speed = clamp_speed(selected);
        result.plan = plan;
        result.ok = true;
        return result;
    } catch (const std::exception& error) {
        result.error = std::string("yaml_invalid:") + error.what();
        return result;
    }
}

ResolveResult resolve_config_file(const Overlay& overlay) {
    ResolveResult result;
    if (overlay.config_file.empty()) {
        result.error = "config_file_missing";
        return result;
    }
    std::ifstream input(overlay.config_file);
    if (!input) {
        result.error = "config_file_missing";
        return result;
    }
    std::stringstream buffer;
    buffer << input.rdbuf();
    return resolve_yaml(buffer.str(), overlay);
}

}  // namespace config
}  // namespace navoa
