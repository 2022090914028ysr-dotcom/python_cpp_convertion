#include "status_logic.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace status_state {
namespace {

const std::unordered_set<std::string> kLoc = {
    "LOCALIZED HIGH", "LOCALIZED LOW", "LOST"};
const std::unordered_set<std::string> kMap = {
    "MAPPING ON", "LOCALIZATION ON", "LOST", "INITIALIZING"};
const std::unordered_set<std::string> kNav = {
    "IDLE", "NAVIGATING", "ARRIVED", "FAILED", "CANCELLED"};

constexpr int kTrajActive = 0;
constexpr int kTrajDeleted = 3;
constexpr int kGoalActive = 1;
constexpr int kGoalSucceeded = 3;
constexpr int kGoalAborted = 4;
constexpr int kGoalPreempted = 5;

std::string ascii_lower(std::string text) {
    for (char& ch : text) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch - 'A' + 'a');
        }
    }
    return text;
}

std::string ascii_upper(std::string text) {
    for (char& ch : text) {
        if (ch >= 'a' && ch <= 'z') {
            ch = static_cast<char>(ch - 'a' + 'A');
        }
    }
    return text;
}

double round_half_even_6(double value) {
    if (!std::isfinite(value)) {
        return value;
    }
    return std::nearbyint(value * 1e6) / 1e6;
}

struct BBox {
    double xmin = 0.0;
    double ymin = 0.0;
    double xmax = 0.0;
    double ymax = 0.0;
};

BBox full_rect(const MapGrid& map) {
    return {map.x0,
            map.y0,
            map.x0 + map.width * map.resolution,
            map.y0 + map.height * map.resolution};
}

BBox tight_rect(const MapGrid& map) {
    const int cells = map.width * map.height;
    if (map.width <= 0 || map.height <= 0 ||
        static_cast<int>(map.data.size()) != cells) {
        return full_rect(map);
    }
    bool any = false;
    int row_min = 0;
    int row_max = 0;
    int col_min = 0;
    int col_max = 0;
    for (int row = 0; row < map.height; ++row) {
        for (int col = 0; col < map.width; ++col) {
            const int value = map.data[row * map.width + col];
            if (value < 0) {
                continue;
            }
            if (!any) {
                row_min = row_max = row;
                col_min = col_max = col;
                any = true;
            } else {
                row_min = std::min(row_min, row);
                row_max = std::max(row_max, row);
                col_min = std::min(col_min, col);
                col_max = std::max(col_max, col);
            }
        }
    }
    if (!any) {
        return full_rect(map);
    }
    return {map.x0 + col_min * map.resolution,
            map.y0 + row_min * map.resolution,
            map.x0 + (col_max + 1) * map.resolution,
            map.y0 + (row_max + 1) * map.resolution};
}

std::optional<int> cell_value(const MapGrid& map, double x, double y) {
    if (!(map.resolution > 0.0) || map.width <= 0 || map.height <= 0) {
        return std::nullopt;
    }
    const int col = static_cast<int>(std::floor((x - map.x0) / map.resolution));
    const int row = static_cast<int>(std::floor((y - map.y0) / map.resolution));
    if (row < 0 || col < 0 || row >= map.height || col >= map.width) {
        return std::nullopt;
    }
    const int index = row * map.width + col;
    if (index < 0 || index >= static_cast<int>(map.data.size())) {
        return std::nullopt;
    }
    return static_cast<int>(map.data[index]);
}

struct JsonValue {
    enum class Kind { Null, Bool, Number, String, Array, Object };
    Kind kind = Kind::Null;
    bool boolean = false;
    bool number_is_float = false;
    std::string text;
    std::vector<JsonValue> array;
    std::vector<std::pair<std::string, JsonValue>> object;
};

class JsonParser {
public:
    explicit JsonParser(std::string text) : text_(std::move(text)) {}

    bool parse(JsonValue& out) {
        skip();
        if (!parse_value(out)) {
            return false;
        }
        skip();
        return index_ == text_.size();
    }

private:
    std::string text_;
    std::size_t index_ = 0;

    void skip() {
        while (index_ < text_.size() &&
               std::isspace(static_cast<unsigned char>(text_[index_]))) {
            ++index_;
        }
    }

    bool consume(char expected) {
        skip();
        if (index_ >= text_.size() || text_[index_] != expected) {
            return false;
        }
        ++index_;
        return true;
    }

    bool parse_value(JsonValue& out) {
        skip();
        if (index_ >= text_.size()) {
            return false;
        }
        const char ch = text_[index_];
        if (ch == '"') {
            return parse_string(out);
        }
        if (ch == '{') {
            return parse_object(out);
        }
        if (ch == '[') {
            return parse_array(out);
        }
        if (ch == 't' || ch == 'f') {
            return parse_bool(out);
        }
        if (ch == 'n') {
            return parse_null(out);
        }
        if (ch == '-' || (ch >= '0' && ch <= '9')) {
            return parse_number(out);
        }
        return false;
    }

    bool parse_string(JsonValue& out) {
        if (!consume('"')) {
            return false;
        }
        std::string value;
        while (index_ < text_.size()) {
            const char ch = text_[index_++];
            if (ch == '"') {
                out.kind = JsonValue::Kind::String;
                out.text = std::move(value);
                return true;
            }
            if (ch != '\\') {
                value.push_back(ch);
                continue;
            }
            if (index_ >= text_.size()) {
                return false;
            }
            const char esc = text_[index_++];
            switch (esc) {
                case '"':
                case '\\':
                case '/':
                    value.push_back(esc);
                    break;
                case 'b':
                    value.push_back('\b');
                    break;
                case 'f':
                    value.push_back('\f');
                    break;
                case 'n':
                    value.push_back('\n');
                    break;
                case 'r':
                    value.push_back('\r');
                    break;
                case 't':
                    value.push_back('\t');
                    break;
                case 'u': {
                    if (index_ + 4 > text_.size()) {
                        return false;
                    }
                    int code = 0;
                    for (int n = 0; n < 4; ++n) {
                        const char hex = text_[index_++];
                        code <<= 4;
                        if (hex >= '0' && hex <= '9') {
                            code += hex - '0';
                        } else if (hex >= 'a' && hex <= 'f') {
                            code += hex - 'a' + 10;
                        } else if (hex >= 'A' && hex <= 'F') {
                            code += hex - 'A' + 10;
                        } else {
                            return false;
                        }
                    }
                    if (code < 0x80) {
                        value.push_back(static_cast<char>(code));
                    } else if (code < 0x800) {
                        value.push_back(static_cast<char>(0xC0 | (code >> 6)));
                        value.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                    } else {
                        value.push_back(static_cast<char>(0xE0 | (code >> 12)));
                        value.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
                        value.push_back(static_cast<char>(0x80 | (code & 0x3F)));
                    }
                    break;
                }
                default:
                    return false;
            }
        }
        return false;
    }

    bool parse_object(JsonValue& out) {
        if (!consume('{')) {
            return false;
        }
        out.kind = JsonValue::Kind::Object;
        skip();
        if (consume('}')) {
            return true;
        }
        while (true) {
            JsonValue key;
            if (!parse_string(key)) {
                return false;
            }
            if (!consume(':')) {
                return false;
            }
            JsonValue child;
            if (!parse_value(child)) {
                return false;
            }
            out.object.emplace_back(key.text, std::move(child));
            skip();
            if (consume('}')) {
                return true;
            }
            if (!consume(',')) {
                return false;
            }
        }
    }

    bool parse_array(JsonValue& out) {
        if (!consume('[')) {
            return false;
        }
        out.kind = JsonValue::Kind::Array;
        skip();
        if (consume(']')) {
            return true;
        }
        while (true) {
            JsonValue child;
            if (!parse_value(child)) {
                return false;
            }
            out.array.push_back(std::move(child));
            skip();
            if (consume(']')) {
                return true;
            }
            if (!consume(',')) {
                return false;
            }
        }
    }

    bool parse_bool(JsonValue& out) {
        if (text_.compare(index_, 4, "true") == 0) {
            index_ += 4;
            out.kind = JsonValue::Kind::Bool;
            out.boolean = true;
            return true;
        }
        if (text_.compare(index_, 5, "false") == 0) {
            index_ += 5;
            out.kind = JsonValue::Kind::Bool;
            out.boolean = false;
            return true;
        }
        return false;
    }

    bool parse_null(JsonValue& out) {
        if (text_.compare(index_, 4, "null") != 0) {
            return false;
        }
        index_ += 4;
        out.kind = JsonValue::Kind::Null;
        return true;
    }

    bool parse_number(JsonValue& out) {
        const std::size_t begin = index_;
        if (text_[index_] == '-') {
            ++index_;
        }
        if (index_ >= text_.size() || text_[index_] < '0' || text_[index_] > '9') {
            return false;
        }
        if (text_[index_] == '0') {
            ++index_;
        } else {
            while (index_ < text_.size() && text_[index_] >= '0' && text_[index_] <= '9') {
                ++index_;
            }
        }
        bool is_float = false;
        if (index_ < text_.size() && text_[index_] == '.') {
            is_float = true;
            ++index_;
            if (index_ >= text_.size() || text_[index_] < '0' || text_[index_] > '9') {
                return false;
            }
            while (index_ < text_.size() && text_[index_] >= '0' && text_[index_] <= '9') {
                ++index_;
            }
        }
        if (index_ < text_.size() && (text_[index_] == 'e' || text_[index_] == 'E')) {
            is_float = true;
            ++index_;
            if (index_ < text_.size() && (text_[index_] == '+' || text_[index_] == '-')) {
                ++index_;
            }
            if (index_ >= text_.size() || text_[index_] < '0' || text_[index_] > '9') {
                return false;
            }
            while (index_ < text_.size() && text_[index_] >= '0' && text_[index_] <= '9') {
                ++index_;
            }
        }
        out.kind = JsonValue::Kind::Number;
        out.number_is_float = is_float;
        out.text = text_.substr(begin, index_ - begin);
        return true;
    }
};

std::string python_number_string(const JsonValue& value) {
    if (!value.number_is_float) {
        return value.text;
    }
    std::ostringstream formatted;
    formatted.setf(std::ios::fmtflags(0), std::ios::floatfield);
    formatted.precision(16);
    formatted << std::stod(value.text);
    std::string text = formatted.str();
    if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
        text.find('E') == std::string::npos) {
        text += ".0";
    }
    return text;
}

std::optional<std::string> python_scalar_string(const JsonValue& value) {
    switch (value.kind) {
        case JsonValue::Kind::Null:
            return std::nullopt;
        case JsonValue::Kind::Bool:
            return value.boolean ? std::string("True") : std::string("False");
        case JsonValue::Kind::Number:
            return python_number_string(value);
        case JsonValue::Kind::String:
            return value.text;
        case JsonValue::Kind::Array:
        case JsonValue::Kind::Object:
            return std::string("<non-scalar>");
    }
    return std::string("<non-scalar>");
}

const JsonValue* find_key(const JsonValue& object, const std::string& key) {
    for (const auto& entry : object.object) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

}  // namespace

const std::unordered_set<std::string>& valid_localization() { return kLoc; }
const std::unordered_set<std::string>& valid_mapping() { return kMap; }
const std::unordered_set<std::string>& valid_navigation() { return kNav; }

double clamp_rate_hz(double rate_hz) {
    return rate_hz < 0.1 ? 0.1 : rate_hz;
}

bool velocity_is_active(double linear_x, double linear_y, double angular_z) {
    const double speed = std::sqrt(linear_x * linear_x + linear_y * linear_y +
                                   angular_z * angular_z);
    return speed > 0.001;
}

OverrideResolution resolve_override(const std::string& key,
                                    const std::unordered_set<std::string>& valid,
                                    const OverrideSource& source) {
    OverrideResolution result;
    if (source.has_ros) {
        if (valid.count(source.ros_text) != 0) {
            result.value = source.ros_text;
            return result;
        }
        result.warnings.push_back("ROS param _" + key + " invalid '" + source.ros_text + "'");
    }
    if (source.has_env) {
        if (valid.count(source.env_text) != 0) {
            result.value = source.env_text;
            return result;
        }
        result.warnings.push_back("Env var STATUS_STATE_" + ascii_upper(key) +
                                  " invalid '" + source.env_text + "'");
    }
    if (!source.config_path.empty()) {
        std::ifstream input(source.config_path);
        if (!input) {
            result.warnings.push_back("Could not read config file " + source.config_path);
            return result;
        }
        std::stringstream buffer;
        buffer << input.rdbuf();
        JsonParser parser(buffer.str());
        JsonValue root;
        if (!parser.parse(root)) {
            result.warnings.push_back("Could not read config file " + source.config_path);
            return result;
        }
        if (root.kind != JsonValue::Kind::Object) {
            throw std::runtime_error("STATUS_STATE_CONFIG root is not an object");
        }
        const JsonValue* child = find_key(root, key);
        if (child != nullptr) {
            const std::optional<std::string> text = python_scalar_string(*child);
            if (text.has_value()) {
                if (valid.count(*text) != 0) {
                    result.value = *text;
                    return result;
                }
                result.warnings.push_back("Config key '" + key + "' invalid '" + *text + "'");
            }
        }
    }
    return result;
}

StatusCore::StatusCore(StatusConfig config) : config_(std::move(config)) {}

void StatusCore::set_localization_override(std::optional<std::string> value) {
    loc_override_ = std::move(value);
}

void StatusCore::set_mapping_override(std::optional<std::string> value) {
    map_override_ = std::move(value);
}

void StatusCore::set_navigation_override(std::optional<std::string> value) {
    nav_override_ = std::move(value);
}

void StatusCore::on_score(double score, double stamp_sec) {
    has_score_ = true;
    score_ = score;
    has_score_stamp_ = true;
    score_stamp_ = stamp_sec;
}

void StatusCore::on_map_control(const std::string& text) {
    has_map_control_ = true;
    map_control_ = text;
}

void StatusCore::on_goal_status(std::optional<int> status) {
    if (!status.has_value()) {
        return;
    }
    has_goal_ = true;
    goal_status_ = *status;
}

void StatusCore::on_twist(double linear_x, double linear_y, double angular_z, double now_sec) {
    if (velocity_is_active(linear_x, linear_y, angular_z)) {
        has_cmd_stamp_ = true;
        cmd_stamp_ = now_sec;
    }
}

bool StatusCore::on_map(const MapGrid& map, double now_sec) {
    const double resolution = round_half_even_6(map.resolution);
    const double x0 = round_half_even_6(map.x0);
    const double y0 = round_half_even_6(map.y0);
    const bool same = has_signature_ && sig_frame_ == map.frame_id && sig_width_ == map.width &&
                      sig_height_ == map.height && sig_resolution_ == resolution &&
                      sig_x0_ == x0 && sig_y0_ == y0;
    map_ = map;
    has_map_ = true;
    if (same) {
        return false;
    }
    has_signature_ = true;
    sig_frame_ = map.frame_id;
    sig_width_ = map.width;
    sig_height_ = map.height;
    sig_resolution_ = resolution;
    sig_x0_ = x0;
    sig_y0_ = y0;
    settling_ = true;
    settle_until_ = now_sec + config_.map_settle_time_s;
    prev_boundary_.reset();
    return true;
}

std::string StatusCore::derive_localization(double now_sec) const {
    if (loc_override_.has_value()) {
        return *loc_override_;
    }
    if (has_score_stamp_) {
        const double elapsed = now_sec - score_stamp_;
        if (elapsed > config_.score_timeout) {
            return "LOST";
        }
    }
    if (has_score_) {
        if (score_ >= config_.score_ok) {
            return "LOCALIZED HIGH";
        }
        if (score_ >= config_.score_warn) {
            return "LOCALIZED LOW";
        }
        return "LOST";
    }
    return "LOCALIZED LOW";
}

std::string StatusCore::derive_mapping(
    const std::function<std::optional<std::vector<int>>()>& trajectories) const {
    if (map_override_.has_value()) {
        return *map_override_;
    }
    if (has_map_control_) {
        const std::string ctrl = ascii_lower(map_control_);
        if (ctrl.find("mapping started") != std::string::npos ||
            ctrl.find("start") != std::string::npos) {
            return "MAPPING ON";
        }
    }
    const std::optional<std::vector<int>> states = trajectories ? trajectories() : std::nullopt;
    if (states.has_value()) {
        for (const int state : *states) {
            if (state == kTrajActive) {
                return "MAPPING ON";
            }
        }
        bool any_valid = false;
        for (const int state : *states) {
            if (state != kTrajDeleted) {
                any_valid = true;
                break;
            }
        }
        if (any_valid) {
            return has_score_ ? "LOCALIZATION ON" : "INITIALIZING";
        }
    }
    if (has_score_) {
        return "INITIALIZING";
    }
    return "LOST";
}

std::string StatusCore::derive_navigation(double now_sec) const {
    if (nav_override_.has_value()) {
        return *nav_override_;
    }
    if (has_goal_) {
        if (goal_status_ == kGoalActive) {
            return "NAVIGATING";
        }
        if (goal_status_ == kGoalSucceeded) {
            return "ARRIVED";
        }
        if (goal_status_ == kGoalAborted) {
            return "FAILED";
        }
        if (goal_status_ == kGoalPreempted) {
            return "CANCELLED";
        }
    }
    if (has_cmd_stamp_) {
        const double elapsed = now_sec - cmd_stamp_;
        if (elapsed <= config_.nav_idle_timeout) {
            return "NAVIGATING";
        }
    }
    return "IDLE";
}

std::optional<std::string> StatusCore::step_boundary(
    double now_sec,
    const std::function<bool(double& x, double& y)>& lookup_xy) {
    if (!has_map_) {
        return std::nullopt;
    }
    if (settling_) {
        if (now_sec < settle_until_) {
            return std::nullopt;
        }
        settling_ = false;
    }
    double x = 0.0;
    double y = 0.0;
    if (!lookup_xy || !lookup_xy(x, y)) {
        return std::nullopt;
    }
    const BBox box = config_.use_tight_bbox ? tight_rect(map_) : full_rect(map_);
    const bool inside = box.xmin <= x && x <= box.xmax && box.ymin <= y && y <= box.ymax;
    const double d_left = x - box.xmin;
    const double d_right = box.xmax - x;
    const double d_bottom = y - box.ymin;
    const double d_top = box.ymax - y;
    const double nearest = std::min(std::min(d_left, d_right), std::min(d_bottom, d_top));
    const double d_edge = inside ? nearest : std::max(-nearest, 0.0);
    const std::optional<int> value = cell_value(map_, x, y);
    const bool on_unknown = !value.has_value() ||
                            (*value == -1 && config_.treat_unknown_as_oob);
    const bool on_wall = value.has_value() && *value >= 0 && *value >= config_.oob_wall_threshold;
    std::string decision;
    if (!inside || on_unknown || on_wall) {
        decision = "OUT_OF_MAP";
    } else if (d_edge < config_.warn_distance_m) {
        decision = "NEAR_BOUNDARY";
    } else if (prev_boundary_.has_value() && *prev_boundary_ == "NEAR_BOUNDARY" &&
               d_edge < config_.warn_distance_m + config_.exit_hysteresis_m) {
        decision = "NEAR_BOUNDARY";
    } else {
        decision = "INSIDE_MAP";
    }
    prev_boundary_ = decision;
    return decision;
}

}  // namespace status_state
