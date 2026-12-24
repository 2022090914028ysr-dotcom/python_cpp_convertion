// ROS-free exploration state machine.
// One tick() is one exploration_loop callback. Time, map, pose, and plans
// are injected. Geometry goes through frontier_core. This class only updates
// state and records actions; it does not publish, sleep, or touch ROS.

#ifndef MARL_MAPPING_EXPLORATION_LOGIC_HPP_
#define MARL_MAPPING_EXPLORATION_LOGIC_HPP_

#include "marl_mapping/frontier_core.hpp"

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace exploration_logic {

struct Params {
    double goal_tolerance = 0.3;
    double goal_timeout = 60.0;
    double post_reach_wait = 2.5;
    double frontier_update_interval = 5.0;
    double goal_check_radius = 30.0;
    double loop_closure_trigger_delay = 20.0;
    double loop_closure_min_distance = 80.0;
    double max_stuck_duration = 120.0;
    double exploration_target_ratio = 0.95;
    double progress_eta_window = 120.0;
    double map_wait_timeout = 60.0;
    double nav_stack_wait = 3.0;
    int max_steps = 500;
    int min_frontier_size = 5;
    int local_radius = 60;
    int max_frontier_resets = 3;
    int snap_radius = 40;
    int loop_closure_max_revisits = 5;
    int plan_empty_threshold = 3;
    int progress_bar_width = 30;
    bool plan_watch_enabled = true;
    bool enable_loop_closure = true;
    bool regional_explore = true;
    bool enable_region_filter = false;
    bool progress_enabled = true;
    bool save_data = true;
    std::string region_shape_mode = "convex_hull";
    std::string exploration_method = "nearest";
    std::string map_frame = "map";
};

enum class ActionKind {
    PublishGoal,
    CancelGoal,
    PublishProgress,
    SaveMap,
    Wait,
    Finish
};

struct Action {
    ActionKind kind = ActionKind::Wait;
    std::string text;
    frontier_core::WorldPoint world;
    frontier_core::GridPoint cell;
    double orientation_w = 1.0;
};

struct HistoryPoint {
    double wx = 0.0;
    double wy = 0.0;
    int gx = 0;
    int gy = 0;
    double time = 0.0;
};

class ExplorationLogic {
public:
    explicit ExplorationLogic(Params params = Params());

    Params& params() { return params_; }
    const Params& params() const { return params_; }

    void set_map(const frontier_core::ClassifiedMap& map);
    void set_pose(bool available, frontier_core::WorldPoint pose);
    void set_frontier_reset_count(int count);

    // plan_callback. pose_count == 0 is an empty global plan.
    void on_plan(int pose_count);

    // run() preamble. Does not sleep. map_wait_should_start is the loop
    // condition at exploration_node.py:1482-1487.
    void begin_map_wait(double now_sec);
    bool map_wait_should_start(double now_sec) const;

    // start_exploration. The 3 second rospy.sleep is a time jump of
    // params.nav_stack_wait; callbacks are not interleaved inside this call.
    // The ROS node uses begin_nav_wait, pumps callbacks, then finish_nav_wait
    // so the same two progress messages are produced without exploring early.
    void start(double now_sec);
    void begin_nav_wait(double now_sec);
    void finish_nav_wait(double now_sec);

    // map_callback metadata change. Uses frontier_core::reproject_grid_state.
    // Call before set_map when the padded map origin, resolution, or size changes.
    void reproject_metadata(const frontier_core::MapInfo& next);

    void tick(double now_sec);
    void on_progress_timer(double now_sec);
    void shutdown();

    const std::vector<Action>& actions() const { return actions_; }
    void clear_actions() { actions_.clear(); }

    bool exploring() const { return exploring_; }
    int step_count() const { return step_count_; }
    const std::string& stored_state() const { return stored_state_; }
    std::string derived_state() const;
    bool has_goal() const { return has_goal_; }
    frontier_core::WorldPoint goal_world() const { return goal_world_; }
    bool has_last_grid() const { return has_last_grid_; }
    frontier_core::GridPoint last_grid() const { return last_grid_; }
    int frontier_reset_count() const { return reset_count_; }
    bool loop_closure_phase() const { return loop_phase_; }
    int loop_closure_count() const { return loop_count_; }
    double explored_ratio() const { return explored_ratio_; }
    const std::vector<frontier_core::GridPoint>& visited() const { return visited_; }
    const std::vector<frontier_core::GridPoint>& failed() const { return failed_; }
    const std::vector<HistoryPoint>& history() const { return history_; }
    const std::vector<frontier_core::GridPoint>& loop_visited_now() const {
        return loop_visited_now_;
    }

private:
    void stop(double now_sec);
    void publish_progress(double now_sec);
    std::optional<double> estimate_eta(double now_sec, double completion);
    void send_goal(frontier_core::GridPoint cell, double now_sec);
    void add_history(frontier_core::WorldPoint world, frontier_core::GridPoint grid,
                     double now_sec);
    std::optional<frontier_core::GridPoint> select_frontier();
    std::optional<frontier_core::GridPoint> select_loop_closure();
    void handle_no_goal(double now_sec);
    void emit(Action action);

    Params params_;
    frontier_core::ClassifiedMap map_;
    bool has_map_ = false;
    double explored_ratio_ = 0.0;

    bool has_pose_ = false;
    frontier_core::WorldPoint pose_;

    bool exploring_ = false;
    int step_count_ = 0;
    std::string stored_state_ = "INITIALIZING";

    bool has_goal_ = false;
    frontier_core::WorldPoint goal_world_;
    std::optional<double> goal_sent_time_;
    bool has_last_grid_ = false;
    frontier_core::GridPoint last_grid_;
    bool has_last_world_ = false;
    frontier_core::WorldPoint last_world_;
    int plan_empty_count_ = 0;
    int reset_count_ = 0;

    std::optional<double> post_reach_time_;
    std::optional<double> last_frontier_update_;
    std::optional<double> no_frontier_since_;
    std::optional<double> stuck_since_;
    std::optional<double> exploration_start_time_;

    bool loop_phase_ = false;
    int loop_count_ = 0;
    std::vector<frontier_core::GridPoint> visited_;
    std::vector<frontier_core::GridPoint> failed_;
    std::vector<frontier_core::GridPoint> loop_visited_now_;
    std::vector<HistoryPoint> history_;

    bool map_wait_armed_ = false;
    double map_wait_origin_ = 0.0;

    std::deque<std::pair<double, double>> progress_samples_;
    std::optional<double> eta_seconds_;
    std::vector<Action> actions_;
};

}  // namespace exploration_logic

#endif
