// Command and mode decisions from script/runner_node.py.
// Exploration and pkill are recorded by the caller. This library does not
// spawn processes or signal other process groups.

#ifndef RUNNER_LOGIC_HPP
#define RUNNER_LOGIC_HPP

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace runner {

struct Pose {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
};

struct TrajectoryPoint {
    int id = 0;
    int state = 0;
};

struct StartRequest {
    std::string configuration_directory;
    std::string configuration_basename;
    bool use_initial_pose = false;
    Pose initial_pose;
    int relative_to = 0;
};

// A resolved map: the .pbstream Cartographer loads plus the .yaml map_server
// serves as /map for navigation.
struct MapPaths {
    std::string pbstream;
    std::string yaml;
};

// One Cartographer service exchange. ready() is the 0.5 s discovery check.
class CartographerApi {
public:
    virtual ~CartographerApi() = default;
    virtual bool ready(const std::string& service_name) = 0;
    virtual bool read_states(std::vector<TrajectoryPoint>& states) = 0;
    virtual bool finish(int trajectory_id) = 0;
    virtual bool start(const StartRequest& request, int& trajectory_id) = 0;
    virtual bool write_state(const std::string& filename) = 0;
};

// Records launch and stop. A running handle is not started twice.
class ExplorationControl {
public:
    virtual ~ExplorationControl() = default;
    virtual void launch() = 0;
    virtual void stop() = 0;
};

// Owns the Cartographer child process: starts it in mapping or localization
// mode, stops it, and reports whether it is running. The runner never boots
// Cartographer on its own — it only starts it when a mode command arrives.
class CartographerControl {
public:
    virtual ~CartographerControl() = default;
    virtual bool start_mapping() = 0;
    virtual bool start_localization(const MapPaths& map) = 0;
    virtual void stop() = 0;
    virtual bool running() const = 0;
};

// Records the patterns Python would pass to pkill. Implementations must not
// execute pkill, kill, or killpg.
class ShutdownHooks {
public:
    virtual ~ShutdownHooks() = default;
    virtual void note_pkill(const std::vector<std::string>& patterns) = 0;
};

struct RunnerConfig {
    std::string config_directory;
    std::string config_mapping = "livox_2d.lua";
    std::string config_localization = "livox_2d_localization.lua";
    std::string map_save_directory;
    std::string map_frame = "map";
    std::string base_frame = "base_link";
    double tf_timeout = 1.0;
};

struct StatusInputs {
    std::optional<std::string> localization;
    std::optional<std::string> mapping;
    std::optional<std::string> navigation;
    std::optional<std::string> boundary;
    std::optional<double> score;
};

struct Emission {
    bool has_mode = false;
    std::string mode;
    bool has_status = false;
    std::string status;
};

class RecordingExploration : public ExplorationControl {
public:
    void launch() override;
    void stop() override;
    void mark_exited();
    bool running() const { return state_ == State::Running; }
    const std::vector<std::string>& events() const { return events_; }

private:
    enum class State { Absent, Running, Exited };
    State state_ = State::Absent;
    std::vector<std::string> events_;
};

class RecordingShutdown : public ShutdownHooks {
public:
    void note_pkill(const std::vector<std::string>& patterns) override;
    const std::vector<std::string>& patterns() const { return patterns_; }

private:
    std::vector<std::string> patterns_;
};

class RunnerCore {
public:
    RunnerCore(RunnerConfig config,
               CartographerApi& cartographer,
               CartographerControl& cartographer_control,
               ExplorationControl& exploration,
               ShutdownHooks& shutdown,
               std::function<std::vector<std::string>()> list_maps,
               std::function<std::optional<MapPaths>(const std::string&)> resolve_map,
               std::function<bool(const std::string&)> save_nav_map,
               std::function<void()> cancel_nav,
               std::function<std::optional<Pose>()> lookup_pose,
               std::function<double()> now_sec);

    void start();
    void command(const std::string& raw_command);
    void cleanup();

    const std::string& mode() const { return mode_; }
    const std::vector<Emission>& emissions() const { return emissions_; }
    void clear_emissions() { emissions_.clear(); }
    void set_inputs(StatusInputs inputs) { inputs_ = std::move(inputs); }
    int pose_lookups() const { return pose_lookups_; }

    static constexpr const char* kStartup = "STARTUP";
    static constexpr const char* kStandby = "STANDBY";
    static constexpr const char* kMapping = "MAPPING";
    static constexpr const char* kLocalization = "LOCALIZATION";
    static constexpr const char* kAutoMapping = "AUTO_MAPPING";
    static constexpr const char* kSwitching = "SWITCHING";
    static constexpr const char* kShutdown = "SHUTTING_DOWN";
    static constexpr const char* kError = "ERROR";

private:
    double now() const;
    void set_mode(const std::string& mode);
    void publish_status();
    std::string build_status();
    bool cartographer_alive();
    std::optional<int> active_trajectory_id();
    int reference_trajectory_id();
    void trajectory_info(std::optional<int>& active_id, std::vector<int>& states);
    bool finish_trajectory(int trajectory_id);
    bool start_trajectory(const std::string& config_basename,
                          const std::optional<Pose>& pose,
                          int relative_to);
    bool write_map(const std::string& path);
    std::optional<Pose> pose();
    void switch_to_mapping();
    void switch_to_localization();
    void switch_to_sensors();
    void switch_to_auto_mapping();
    void load_map(const std::optional<std::string>& name);
    void save_map(const std::optional<std::string>& name);
    void cancel_navigation();

    RunnerConfig config_;
    CartographerApi& cartographer_;
    CartographerControl& cartographer_control_;
    ExplorationControl& exploration_;
    ShutdownHooks& shutdown_;
    std::function<std::vector<std::string>()> list_maps_;
    std::function<std::optional<MapPaths>(const std::string&)> resolve_map_;
    std::function<bool(const std::string&)> save_nav_map_;
    std::function<void()> cancel_nav_;
    std::function<std::optional<Pose>()> lookup_pose_;
    std::function<double()> now_sec_;
    std::string mode_ = kStartup;
    StatusInputs inputs_;
    std::vector<Emission> emissions_;
    int pose_lookups_ = 0;
};

std::string json_quote(const std::string& text);
std::string json_number(double value);
std::string normpath(const std::string& path);

}  // namespace runner

#endif
