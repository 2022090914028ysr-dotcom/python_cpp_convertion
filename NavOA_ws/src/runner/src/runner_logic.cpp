#include "runner_logic.hpp"

#include <algorithm>
#include <cctype>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <sstream>
#include <vector>

namespace runner {
namespace {

constexpr int kActive = 0;
constexpr int kFinished = 1;
constexpr const char* kGetStates = "/get_trajectory_states";
constexpr const char* kFinish = "/finish_trajectory";
constexpr const char* kStart = "/start_trajectory";
constexpr const char* kWrite = "/write_state";
constexpr const char* kSwitchError =
    "Mode switch failed \xE2\x80\x94 see /runner/log for details";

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

std::string ascii_lower(std::string text) {
    for (char& ch : text) {
        if (ch >= 'A' && ch <= 'Z') {
            ch = static_cast<char>(ch - 'A' + 'a');
        }
    }
    return text;
}

bool starts_with(const std::string& text, const std::string& prefix) {
    return text.size() >= prefix.size() && text.compare(0, prefix.size(), prefix) == 0;
}

std::pair<std::string, std::optional<std::string>> split_once(const std::string& text) {
    std::size_t index = 0;
    while (index < text.size() && std::isspace(static_cast<unsigned char>(text[index]))) {
        ++index;
    }
    std::size_t token = index;
    while (token < text.size() && !std::isspace(static_cast<unsigned char>(text[token]))) {
        ++token;
    }
    std::string first = text.substr(index, token - index);
    while (token < text.size() && std::isspace(static_cast<unsigned char>(text[token]))) {
        ++token;
    }
    if (token >= text.size()) {
        return {first, std::nullopt};
    }
    return {first, text.substr(token)};
}

bool ends_with(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string join_path(const std::string& directory, const std::string& name) {
    if (!name.empty() && name.front() == '/') {
        return name;
    }
    if (directory.empty()) {
        return name;
    }
    if (directory.back() == '/') {
        return directory + name;
    }
    return directory + "/" + name;
}

std::string rounded_stamp(double now_sec) {
    const int previous = std::fegetround();
    std::fesetround(FE_TONEAREST);
    const double rounded = std::nearbyint(now_sec);
    std::fesetround(previous);
    std::ostringstream out;
    out << static_cast<long long>(rounded);
    return out.str();
}

void append_utf8_json(std::string& out, const std::string& text) {
    out.push_back('"');
    for (std::size_t index = 0; index < text.size();) {
        const unsigned char byte = static_cast<unsigned char>(text[index]);
        if (byte == '"' || byte == '\\') {
            out.push_back('\\');
            out.push_back(static_cast<char>(byte));
            ++index;
            continue;
        }
        if (byte == '\b') {
            out += "\\b";
            ++index;
            continue;
        }
        if (byte == '\f') {
            out += "\\f";
            ++index;
            continue;
        }
        if (byte == '\n') {
            out += "\\n";
            ++index;
            continue;
        }
        if (byte == '\r') {
            out += "\\r";
            ++index;
            continue;
        }
        if (byte == '\t') {
            out += "\\t";
            ++index;
            continue;
        }
        if (byte < 0x20) {
            char buffer[8];
            std::snprintf(buffer, sizeof(buffer), "\\u%04x", byte);
            out += buffer;
            ++index;
            continue;
        }
        if (byte < 0x80) {
            out.push_back(static_cast<char>(byte));
            ++index;
            continue;
        }
        std::uint32_t codepoint = 0;
        std::size_t length = 0;
        if ((byte & 0xE0) == 0xC0 && index + 1 < text.size()) {
            codepoint = byte & 0x1F;
            length = 2;
        } else if ((byte & 0xF0) == 0xE0 && index + 2 < text.size()) {
            codepoint = byte & 0x0F;
            length = 3;
        } else if ((byte & 0xF8) == 0xF0 && index + 3 < text.size()) {
            codepoint = byte & 0x07;
            length = 4;
        } else {
            char buffer[8];
            std::snprintf(buffer, sizeof(buffer), "\\u%04x", byte);
            out += buffer;
            ++index;
            continue;
        }
        bool valid = true;
        for (std::size_t extra = 1; extra < length; ++extra) {
            const unsigned char next = static_cast<unsigned char>(text[index + extra]);
            if ((next & 0xC0) != 0x80) {
                valid = false;
                break;
            }
            codepoint = (codepoint << 6) | (next & 0x3F);
        }
        if (!valid || codepoint > 0xFFFF) {
            char buffer[8];
            std::snprintf(buffer, sizeof(buffer), "\\u%04x", byte);
            out += buffer;
            ++index;
            continue;
        }
        char buffer[8];
        std::snprintf(buffer, sizeof(buffer), "\\u%04x", codepoint);
        out += buffer;
        index += length;
    }
    out.push_back('"');
}

}  // namespace

std::string normpath(const std::string& path) {
    if (path.empty()) {
        return ".";
    }
    const bool absolute = path.front() == '/';
    std::vector<std::string> parts;
    std::string current;
    const auto flush = [&]() {
        if (current.empty() || current == ".") {
            current.clear();
            return;
        }
        if (current == "..") {
            if (!parts.empty() && parts.back() != "..") {
                parts.pop_back();
            } else if (!absolute) {
                parts.push_back("..");
            }
        } else {
            parts.push_back(current);
        }
        current.clear();
    };
    for (char ch : path) {
        if (ch == '/') {
            flush();
        } else {
            current.push_back(ch);
        }
    }
    flush();
    if (absolute) {
        std::string out = "/";
        for (std::size_t index = 0; index < parts.size(); ++index) {
            if (index != 0) {
                out += "/";
            }
            out += parts[index];
        }
        return out;
    }
    if (parts.empty()) {
        return ".";
    }
    std::string out;
    for (std::size_t index = 0; index < parts.size(); ++index) {
        if (index != 0) {
            out += "/";
        }
        out += parts[index];
    }
    return out;
}

std::string json_quote(const std::string& text) {
    std::string out;
    append_utf8_json(out, text);
    return out;
}

std::string json_number(double value) {
    if (std::isnan(value)) {
        return "NaN";
    }
    if (std::isinf(value)) {
        return value > 0.0 ? "Infinity" : "-Infinity";
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.16g", value);
    std::string text(buffer);
    if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
        text.find('E') == std::string::npos) {
        text += ".0";
    }
    return text;
}

void RecordingExploration::launch() {
    if (state_ != State::Absent) {
        events_.push_back("query");
    }
    if (state_ == State::Running) {
        events_.push_back("launch_skipped");
        return;
    }
    events_.push_back("launch");
    state_ = State::Running;
}

void RecordingExploration::stop() {
    if (state_ == State::Absent) {
        return;
    }
    events_.push_back("stop");
    state_ = State::Absent;
}

void RecordingExploration::mark_exited() {
    if (state_ == State::Running) {
        state_ = State::Exited;
    }
}

void RecordingShutdown::note_pkill(const std::vector<std::string>& patterns) {
    patterns_.insert(patterns_.end(), patterns.begin(), patterns.end());
}

RunnerCore::RunnerCore(RunnerConfig config,
                       CartographerApi& cartographer,
                       CartographerControl& cartographer_control,
                       ExplorationControl& exploration,
                       ShutdownHooks& shutdown,
                       std::function<std::vector<std::string>()> list_maps,
                       std::function<std::optional<MapPaths>(const std::string&)> resolve_map,
                       std::function<bool(const std::string&)> save_nav_map,
                       std::function<void()> cancel_nav,
                       std::function<std::optional<Pose>()> lookup_pose,
                       std::function<double()> now_sec)
    : config_(std::move(config)),
      cartographer_(cartographer),
      cartographer_control_(cartographer_control),
      exploration_(exploration),
      shutdown_(shutdown),
      list_maps_(std::move(list_maps)),
      resolve_map_(std::move(resolve_map)),
      save_nav_map_(std::move(save_nav_map)),
      cancel_nav_(std::move(cancel_nav)),
      lookup_pose_(std::move(lookup_pose)),
      now_sec_(std::move(now_sec)) {}

double RunnerCore::now() const {
    return now_sec_ ? now_sec_() : 0.0;
}

void RunnerCore::cancel_navigation() {
    if (cancel_nav_) {
        try {
            cancel_nav_();
        } catch (...) {
        }
    }
}

void RunnerCore::start() {
    set_mode(kStandby);
}

void RunnerCore::command(const std::string& raw_command) {
    const std::string text = trim_copy(raw_command);
    const std::string lower = ascii_lower(text);
    if (lower == "mode:mapping" || lower == "start_mapping") {
        switch_to_mapping();
    } else if (lower == "mode:localization" || lower == "stop_mapping") {
        switch_to_localization();
    } else if (lower == "mode:sensors") {
        switch_to_sensors();
    } else if (lower == "mode:auto_mapping") {
        switch_to_auto_mapping();
    } else if (starts_with(lower, "save_map") || starts_with(lower, "save map")) {
        const auto parts = split_once(text);
        std::optional<std::string> name;
        if (parts.second.has_value()) {
            name = trim_copy(*parts.second);
        }
        save_map(name);
    } else if (starts_with(lower, "load_map") || starts_with(lower, "load map")) {
        const auto parts = split_once(text);
        std::optional<std::string> name;
        if (parts.second.has_value()) {
            name = trim_copy(*parts.second);
        }
        load_map(name);
    } else if (lower == "list_maps" || lower == "list maps") {
        publish_status();
    } else if (lower == "status") {
        publish_status();
    } else if (lower == "shutdown") {
        cleanup();
        set_mode(kShutdown);
    }
}

void RunnerCore::cleanup() {
    cancel_navigation();
    cartographer_control_.stop();
    shutdown_.note_pkill({"move_base", "map_server", "amcl"});
    exploration_.stop();
}

void RunnerCore::set_mode(const std::string& mode) {
    mode_ = mode;
    Emission emission;
    emission.has_mode = true;
    emission.mode = mode;
    emission.has_status = true;
    emission.status = build_status();
    emissions_.push_back(std::move(emission));
}

void RunnerCore::publish_status() {
    Emission emission;
    emission.has_status = true;
    emission.status = build_status();
    emissions_.push_back(std::move(emission));
}

std::string RunnerCore::build_status() {
    std::optional<int> active_id;
    std::vector<int> states;
    trajectory_info(active_id, states);
    const bool alive = cartographer_alive();
    std::vector<std::string> maps;
    if (list_maps_) {
        try {
            maps = list_maps_();
        } catch (...) {
            maps.clear();
        }
    }
    maps.erase(std::remove_if(maps.begin(), maps.end(),
                             [](const std::string& name) {
                                 return name.size() < 9 ||
                                        name.compare(name.size() - 9, 9, ".pbstream") != 0;
                             }),
               maps.end());
    std::sort(maps.begin(), maps.end());

    std::string json = "{";
    json += "\"mode\": " + json_quote(mode_);
    json += ", \"timestamp\": " + json_number(now());
    json += ", \"trajectory\": {\"active_id\": ";
    json += active_id.has_value() ? std::to_string(*active_id) : "null";
    json += ", \"all_states\": [";
    for (std::size_t index = 0; index < states.size(); ++index) {
        if (index != 0) {
            json += ", ";
        }
        json += std::to_string(states[index]);
    }
    json += "]}";
    const auto present = [](const std::optional<std::string>& value) {
        return value.has_value() && !value->empty() ? *value : std::string("UNKNOWN");
    };
    json += ", \"loc_status\": " + json_quote(present(inputs_.localization));
    json += ", \"loc_score\": ";
    json += inputs_.score.has_value() ? json_number(*inputs_.score) : "null";
    json += ", \"map_status\": " + json_quote(present(inputs_.mapping));
    json += ", \"nav_status\": " + json_quote(present(inputs_.navigation));
    json += ", \"oob_status\": " + json_quote(present(inputs_.boundary));
    json += ", \"maps\": [";
    for (std::size_t index = 0; index < maps.size(); ++index) {
        if (index != 0) {
            json += ", ";
        }
        json += json_quote(maps[index]);
    }
    json += "]";
    json += std::string(", \"cartographer_alive\": ") + (alive ? "true" : "false");
    json += ", \"sensors_always_on\": true";
    json += ", \"error\": " + json_quote(mode_ == kError ? kSwitchError : "");
    json += "}";
    return json;
}

bool RunnerCore::cartographer_alive() {
    return cartographer_control_.running();
}

std::optional<int> RunnerCore::active_trajectory_id() {
    if (!cartographer_.ready(kGetStates)) {
        return std::nullopt;
    }
    std::vector<TrajectoryPoint> states;
    if (!cartographer_.read_states(states)) {
        return std::nullopt;
    }
    for (int index = static_cast<int>(states.size()) - 1; index >= 0; --index) {
        if (states[static_cast<std::size_t>(index)].state == kActive) {
            return states[static_cast<std::size_t>(index)].id;
        }
    }
    return std::nullopt;
}

int RunnerCore::reference_trajectory_id() {
    if (!cartographer_.ready(kGetStates)) {
        return 0;
    }
    std::vector<TrajectoryPoint> states;
    if (!cartographer_.read_states(states)) {
        return 0;
    }
    for (const TrajectoryPoint& point : states) {
        if (point.state == kFinished) {
            return point.id;
        }
    }
    return 0;
}

void RunnerCore::trajectory_info(std::optional<int>& active_id, std::vector<int>& states) {
    active_id.reset();
    states.clear();
    if (!cartographer_.ready(kGetStates)) {
        return;
    }
    std::vector<TrajectoryPoint> points;
    if (!cartographer_.read_states(points)) {
        return;
    }
    std::vector<std::pair<int, int>> ordered;
    for (const TrajectoryPoint& point : points) {
        bool found = false;
        for (auto& entry : ordered) {
            if (entry.first == point.id) {
                entry.second = point.state;
                found = true;
                break;
            }
        }
        if (!found) {
            ordered.emplace_back(point.id, point.state);
        }
        if (point.state == kActive) {
            active_id = point.id;
        }
    }
    states.reserve(ordered.size());
    for (const auto& entry : ordered) {
        states.push_back(entry.second);
    }
}

bool RunnerCore::finish_trajectory(int trajectory_id) {
    if (!cartographer_.ready(kFinish)) {
        return false;
    }
    return cartographer_.finish(trajectory_id);
}

bool RunnerCore::start_trajectory(const std::string& config_basename,
                                  const std::optional<Pose>& pose,
                                  int relative_to) {
    if (!cartographer_.ready(kStart)) {
        return false;
    }
    StartRequest request;
    request.configuration_directory = config_.config_directory;
    request.configuration_basename = config_basename;
    request.relative_to = relative_to;
    if (pose.has_value()) {
        request.use_initial_pose = true;
        request.initial_pose = *pose;
    }
    int trajectory_id = 0;
    return cartographer_.start(request, trajectory_id);
}

bool RunnerCore::write_map(const std::string& path) {
    if (!cartographer_.ready(kWrite)) {
        return false;
    }
    return cartographer_.write_state(path);
}

std::optional<Pose> RunnerCore::pose() {
    ++pose_lookups_;
    if (!lookup_pose_) {
        return std::nullopt;
    }
    return lookup_pose_();
}

void RunnerCore::switch_to_mapping() {
    set_mode(kSwitching);
    cancel_navigation();
    exploration_.stop();
    if (!cartographer_control_.start_mapping()) {
        set_mode(kError);
        return;
    }
    set_mode(kMapping);
}

void RunnerCore::switch_to_localization() {
    load_map(std::nullopt);
}

void RunnerCore::load_map(const std::optional<std::string>& name) {
    set_mode(kSwitching);
    cancel_navigation();
    exploration_.stop();
    std::optional<MapPaths> map;
    if (resolve_map_) {
        try {
            map = resolve_map_(name.value_or(""));
        } catch (...) {
            map = std::nullopt;
        }
    }
    if (!map.has_value() || map->pbstream.empty()) {
        set_mode(kError);
        return;
    }
    if (!cartographer_control_.start_localization(*map)) {
        set_mode(kError);
        return;
    }
    set_mode(kLocalization);
}

void RunnerCore::switch_to_sensors() {
    set_mode(kSwitching);
    cancel_navigation();
    cartographer_control_.stop();
    exploration_.stop();
    set_mode(kStandby);
}

void RunnerCore::switch_to_auto_mapping() {
    set_mode(kSwitching);
    if (!cartographer_control_.start_mapping()) {
        set_mode(kError);
        return;
    }
    exploration_.launch();
    set_mode(kAutoMapping);
}

void RunnerCore::save_map(const std::optional<std::string>& name) {
    std::string filename;
    if (name.has_value() && !name->empty()) {
        filename = *name;
        if (!ends_with(filename, ".pbstream")) {
            filename += ".pbstream";
        }
    } else {
        filename = "map_" + rounded_stamp(now()) + ".pbstream";
    }
    const std::string pbstream_path = join_path(config_.map_save_directory, filename);
    write_map(pbstream_path);
    // Also render the .pgm + .yaml; map_server needs them to serve /map.
    if (save_nav_map_) {
        const std::string stem = pbstream_path.substr(0, pbstream_path.size() - 9);
        try {
            save_nav_map_(stem);
        } catch (...) {
        }
    }
    publish_status();
}

}  // namespace runner
