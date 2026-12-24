// Status decisions copied from script/status_state.py.
// Time comparisons, priority, and publish/suppress results stay with that file.

#ifndef RUNNER_STATUS_LOGIC_HPP
#define RUNNER_STATUS_LOGIC_HPP

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace status_state {

struct MapGrid {
    std::string frame_id;
    double resolution = 0.0;
    int width = 0;
    int height = 0;
    double x0 = 0.0;
    double y0 = 0.0;
    std::vector<int8_t> data;
};

struct StatusConfig {
    double score_ok = 0.7;
    double score_warn = 0.3;
    double score_timeout = 5.0;
    double nav_idle_timeout = 2.0;
    double warn_distance_m = 0.5;
    double exit_hysteresis_m = 0.1;
    bool treat_unknown_as_oob = true;
    bool use_tight_bbox = true;
    double map_settle_time_s = 3.0;
    int oob_wall_threshold = 90;
};

struct OverrideSource {
    bool has_ros = false;
    std::string ros_text;
    bool has_env = false;
    std::string env_text;
    // Empty means STATUS_STATE_CONFIG is unset or empty. Python treats both as absent.
    std::string config_path;
};

struct OverrideResolution {
    std::optional<std::string> value;
    std::vector<std::string> warnings;
};

const std::unordered_set<std::string>& valid_localization();
const std::unordered_set<std::string>& valid_mapping();
const std::unordered_set<std::string>& valid_navigation();

// Python max(rate, 0.1).
double clamp_rate_hz(double rate_hz);

// math.sqrt(lx^2 + ly^2 + az^2) > 0.001. linear.z is not part of the speed.
bool velocity_is_active(double linear_x, double linear_y, double angular_z);

OverrideResolution resolve_override(const std::string& key,
                                    const std::unordered_set<std::string>& valid,
                                    const OverrideSource& source);

class StatusCore {
public:
    explicit StatusCore(StatusConfig config = {});

    void set_localization_override(std::optional<std::string> value);
    void set_mapping_override(std::optional<std::string> value);
    void set_navigation_override(std::optional<std::string> value);

    void on_score(double score, double stamp_sec);
    void on_map_control(const std::string& text);
    // Empty goal lists do not clear a previous status. nullopt means "no update".
    void on_goal_status(std::optional<int> status);
    void on_twist(double linear_x, double linear_y, double angular_z, double now_sec);
    // Returns true when this message starts a settle window.
    bool on_map(const MapGrid& map, double now_sec);

    std::string derive_localization(double now_sec) const;
    std::string derive_mapping(
        const std::function<std::optional<std::vector<int>>()>& trajectories) const;
    std::string derive_navigation(double now_sec) const;

    // nullopt means the Python node does not publish /monitor_map_boundary.
    // A published value updates the hysteresis memory, matching the main loop.
    std::optional<std::string> step_boundary(
        double now_sec,
        const std::function<bool(double& x, double& y)>& lookup_xy);

    const StatusConfig& config() const { return config_; }

private:
    StatusConfig config_;
    std::optional<std::string> loc_override_;
    std::optional<std::string> map_override_;
    std::optional<std::string> nav_override_;

    bool has_score_ = false;
    double score_ = 0.0;
    bool has_score_stamp_ = false;
    double score_stamp_ = 0.0;

    bool has_map_control_ = false;
    std::string map_control_;

    bool has_goal_ = false;
    int goal_status_ = 0;

    bool has_cmd_stamp_ = false;
    double cmd_stamp_ = 0.0;

    bool has_map_ = false;
    MapGrid map_;
    bool has_signature_ = false;
    std::string sig_frame_;
    int sig_width_ = 0;
    int sig_height_ = 0;
    double sig_resolution_ = 0.0;
    double sig_x0_ = 0.0;
    double sig_y0_ = 0.0;

    bool settling_ = false;
    double settle_until_ = 0.0;
    std::optional<std::string> prev_boundary_;
};

}  // namespace status_state

#endif
