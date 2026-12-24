/*
Control decisions from the production NavOA_core loop.

The branch order follows NavOA_core.py. That file is GPL-3.0-or-later, so
this file is too. This class does not include ROS. A fake planning backend
can exercise every branch without a ROS master, a motor, or the real solver.

/NavOA_plan carries this cycle's optimized trajectory. Reference state is
not a substitute for it. Point markers use the same cycle's obstacle slices.
*/
#ifndef NAVOA_CORE_HPP
#define NAVOA_CORE_HPP

#include <string>
#include <vector>

namespace navoa {
namespace core {

struct CoreConfig {
    /* Python attribute defaults. The limo launch overrides several of them. */
    bool require_explicit_goal = false;
    double goal_tolerance = 0.20;
    double external_timeout_sec = 1.0;
    bool heading_enabled = true;
    double heading_enter = 1.0;
    double heading_exit = 0.25;
    double heading_min_distance = 0.30;
    double heading_kp = 1.2;
    double heading_angular_speed = 0.45;
    double heading_angular_accel = 2.0;
    bool return_to_previous_goal = true;
    double return_timeout_sec = 5.0;
    bool goal_button_enabled = false;
    bool refresh_initial_path = false;
    bool include_initial_path_direction = false;
    bool use_depth_obstacles = false;
    double ref_speed = 0.5;
    int button_id = 9;
    int button_press_event = 1;
    int button_release_event = 0;
    double button_release_delay = 0.10;
    bool button_send_release = true;
    double robot_length = 0.55;
    double robot_width = 0.45;
    double marker_z = 1.0;
};

/* Launch values that differ from the Python defaults above. */
inline CoreConfig limo_launch_config() {
    CoreConfig config;
    config.require_explicit_goal = true;
    config.heading_angular_speed = 1.0;
    config.refresh_initial_path = true;
    config.ref_speed = 0.5;
    return config;
}

struct PathPoint {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    double gear = 1.0;
};

struct Cloud {
    bool none = true;
    int count = 0;
    /* (2, count), row-major, index row * count + point. */
    std::vector<float> xy;
};

struct PlanResult {
    bool command_valid = false;
    bool arrive = false;
    bool stop = false;
    double v = 0.0;
    double w = 0.0;
    /* (3, count), row-major. This is the reference trajectory, not the optimized plan. */
    std::vector<float> ref_s;
    /* True only for this forward's last successful round. Arrival and failure leave it false. */
    bool plan_ready = false;
    std::vector<float> opt_s;
    /* True only when that same round ran DUNE on a non-empty cloud and both slices copied. */
    bool obstacles_present = false;
    /* (2, n) and (2, k), x row then y row. */
    std::vector<float> dune_xy;
    std::vector<float> nrmp_xy;
};

/*
  packed is (frames, 2, count): frame 0 stores x at [j] and y at [count + j].
  keep columns are copied, and y is read with the original count stride.
  The output is (2, keep), so its y row starts at keep. A bad size or keep
  outside 1..count returns false and clears the output.
*/
inline bool copy_frame0_xy(const std::vector<float>& packed, int frames, int count, int keep, std::vector<float>& out) {
    out.clear();
    if (frames <= 0 || count <= 0 || keep <= 0 || keep > count) return false;
    if (packed.size() != static_cast<size_t>(frames) * 2u * static_cast<size_t>(count)) return false;
    out.resize(static_cast<size_t>(2 * keep));
    for (int column = 0; column < keep; ++column) {
        out[static_cast<size_t>(column)] = packed[static_cast<size_t>(column)];
        out[static_cast<size_t>(keep + column)] = packed[static_cast<size_t>(count + column)];
    }
    return true;
}

struct Xyz {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
};

struct ButtonCommand {
    bool press = false;
    bool cancel_release = false;
    bool arm_release = false;
    int id = 9;
    int press_event = 1;
    int release_event = 0;
    double release_delay = 0.10;
};

struct RobotMarker {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    double scale_x = 0.0;
    double scale_y = 0.0;
    double scale_z = 0.0;
};

bool depth_message_current(double now_sec, double stamp_sec, double timeout_sec);
std::vector<Xyz> transform_points(const std::vector<Xyz>& points, const double quaternion_xyzw[4], const double translation[3]);
Cloud voxel_unique_xy(const std::vector<Xyz>& world, double voxel);
Cloud merge_clouds(const Cloud& lidar, const Cloud& depth);
RobotMarker make_robot_marker(double x, double y, double yaw, double length, double width, double marker_z);

class PlanningBackend {
public:
    virtual ~PlanningBackend() = default;
    virtual void reset() = 0;
    virtual void set_reference_speed(double speed) = 0;
    virtual void update_initial_path_from_goal(const double start[3], const double goal[3]) = 0;
    virtual void update_initial_path_from_waypoints(const std::vector<PathPoint>& waypoints) = 0;
    virtual void set_initial_path(const std::vector<PathPoint>& path) = 0;
    virtual bool has_path() const = 0;
    virtual std::vector<double> path_xy_yaw_gear() const = 0;
    virtual PlanResult forward(const double state[3], const Cloud& cloud) = 0;
};

struct TickInput {
    double now_sec = 0.0;
    bool state_tf_ok = false;
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    bool depth_fresh = true;
};

struct Decision {
    bool publish = false;
    double linear_x = 0.0;
    double angular_z = 0.0;
    bool planner_called = false;
    bool include_initial_path = false;
    bool publish_ref_state = false;
    std::vector<float> ref_s;
    bool publish_plan = false;
    std::vector<float> opt_s;
    bool publish_point_markers = false;
    std::vector<float> dune_xy;
    std::vector<float> nrmp_xy;
    bool publish_robot_marker = false;
    double marker_x = 0.0;
    double marker_y = 0.0;
    double marker_yaw = 0.0;
    ButtonCommand button;
    std::string branch;
};

class Controller {
public:
    Controller(PlanningBackend& backend, CoreConfig config);

    Decision tick(const TickInput& input);

    void on_goal(double x, double y, double yaw);
    void on_path(const std::vector<PathPoint>& path);
    void on_waypoints(const std::vector<PathPoint>& waypoints);
    ButtonCommand take_button_command();
    void on_external_cmd(double linear_x, double angular_z, double now_sec);
    void on_external_enable(bool enabled, double now_sec);
    /* Robot state must already exist. Empty clears the cloud. TF failure keeps it. */
    void on_scan_cloud(bool tf_ok, bool empty, const Cloud& cloud);
    void on_depth_cloud(const Cloud& cloud);

    bool has_robot_state() const;
    bool planning_finished() const;
    bool explicit_goal_active() const;
    bool heading_active() const;
    bool external_forced() const;
    bool external_active() const;
    bool has_obstacle_cloud() const;
    int obstacle_count() const;
    bool has_goal() const;
    bool goal_button_standing() const;

private:
    PlanningBackend& backend_;
    CoreConfig config_;
    bool has_state_ = false;
    double state_x_ = 0.0;
    double state_y_ = 0.0;
    double state_yaw_ = 0.0;
    bool has_goal_ = false;
    double goal_x_ = 0.0;
    double goal_y_ = 0.0;
    double goal_yaw_ = 0.0;
    bool has_previous_goal_ = false;
    double previous_x_ = 0.0;
    double previous_y_ = 0.0;
    double previous_yaw_ = 0.0;
    bool explicit_goal_ = false;
    bool planning_finished_ = false;
    bool heading_active_ = false;
    bool heading_goal_changed_ = false;
    double heading_angular_z_ = 0.0;
    double heading_last_time_ = 0.0;
    bool external_active_ = false;
    bool external_forced_ = false;
    double external_v_ = 0.0;
    double external_w_ = 0.0;
    double external_last_sec_ = 0.0;
    bool external_last_valid_ = false;
    bool goal_reached_valid_ = false;
    double goal_reached_sec_ = 0.0;
    bool button_sent_ = false;
    bool button_standing_ = false;
    ButtonCommand pending_button_;
    Cloud cloud_;
    Cloud depth_cloud_;
    int waypoint_count_ = 0;

    void release_external();
    void queue_walk_button();
    void remember_goal(double x, double y, double yaw);
    void install_goal_path();
    void fill_tracking(Decision& decision, const PlanResult& planned) const;
    Decision publish_external(const std::string& branch) const;
    Decision publish_zero(const std::string& branch) const;
    /* A command that is not finite is published as zero. Finite commands pass through. */
    Decision finish(Decision decision) const;
};

}  // namespace core
}  // namespace navoa

#endif
