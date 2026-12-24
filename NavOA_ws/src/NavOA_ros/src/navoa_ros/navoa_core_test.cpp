/*
Fixed-input tests of the control branches. GPL-3.0-or-later.

The planner here is a script. Nothing in this file links ROS, RKNN, or
OSQP, and nothing here is a motor or downstream-chain acceptance test.
*/
#include "navoa_config.hpp"
#include "navoa_core.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void expect(bool ok, const std::string& name) {
    if (ok) {
        std::cout << "PASS " << name << "\n";
        return;
    }
    std::cout << "FAIL " << name << "\n";
    ++g_failures;
}

class FakePlanner : public navoa::core::PlanningBackend {
public:
    navoa::core::PlanResult script;
    int reset_count = 0;
    int forward_count = 0;
    int last_points = -1;
    bool last_none = true;
    bool path = false;
    double speed = 0.0;

    std::vector<navoa::core::PathPoint> last_waypoints;
    std::vector<float> last_xy;

    void reset() override { ++reset_count; }
    void set_reference_speed(double value) override { speed = value; }
    void update_initial_path_from_goal(const double[3], const double[3]) override { path = true; }
    void update_initial_path_from_waypoints(const std::vector<navoa::core::PathPoint>& points) override {
        last_waypoints = points;
        path = true;
    }
    void set_initial_path(const std::vector<navoa::core::PathPoint>& points) override { path = !points.empty(); }
    bool has_path() const override { return path; }
    std::vector<double> path_xy_yaw_gear() const override { return path ? std::vector<double>{0, 0, 0, 1} : std::vector<double>{}; }
    navoa::core::PlanResult forward(const double[3], const navoa::core::Cloud& cloud) override {
        ++forward_count;
        last_none = cloud.none;
        last_points = cloud.count;
        last_xy = cloud.xy;
        return script;
    }
};

navoa::core::TickInput pose(double now, double x, double y, double yaw) {
    navoa::core::TickInput input;
    input.now_sec = now;
    input.state_tf_ok = true;
    input.x = x;
    input.y = y;
    input.yaw = yaw;
    input.depth_fresh = true;
    return input;
}

void test_external() {
    FakePlanner planner;
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.on_external_enable(true, 0.0);
    control.on_external_cmd(0.25, -0.4, 0.0);
    auto first = control.tick(pose(0.0, 0, 0, 0));
    auto later = control.tick(pose(30.0, 0, 0, 0));
    expect(first.branch == "external_forced" && later.branch == "external_forced", "forced branch stays");
    expect(first.publish && later.publish && first.linear_x == 0.25 && later.angular_z == -0.4, "forced velocity kept");
    expect(planner.forward_count == 0 && control.external_forced(), "forced does not call planner");

    FakePlanner timed;
    navoa::core::Controller released(timed, navoa::core::limo_launch_config());
    released.on_external_cmd(0.15, 0.2, 0.0);
    auto held = released.tick(pose(0.4, 0, 0, 0));
    auto expired = released.tick(pose(1.2, 0, 0, 0));
    expect(held.branch == "external" && held.linear_x == 0.15 && held.angular_z == 0.2, "external inside timeout");
    expect(expired.branch == "no_explicit_goal" && expired.linear_x == 0.0 && expired.angular_z == 0.0, "external falls through");
    expect(timed.forward_count == 0 && !released.external_active(), "expired external does not plan");

    released.on_goal(0.05, 0.0, 0.0);
    released.on_external_enable(true, 2.0);
    released.on_external_cmd(0.15, 0.2, 2.0);
    auto overridden = released.tick(pose(2.0, 0.0, 0.0, 0.0));
    expect(overridden.branch == "external_forced" && overridden.linear_x == 0.15 && overridden.angular_z == 0.2,
           "forced beats an already stored close goal");
    expect(timed.forward_count == 0, "forced goal still skips planner");
    released.on_goal(3.0, 0.0, 0.0);
    expect(!released.external_forced() && !released.external_active(), "new goal releases forced external");
}

void test_goal_and_path() {
    FakePlanner planner;
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.on_goal(5.0, 0.0, 0.0);
    auto missing = control.tick(pose(0.0, 0.0, 0.0, 0.0));
    expect(missing.branch == "no_path" && missing.publish && missing.linear_x == 0.0, "goal before state has no path");
    expect(!missing.planner_called && planner.forward_count == 0 && planner.reset_count == 0, "no-path does not call planner");
    expect(control.explicit_goal_active() && !planner.has_path(), "goal is stored without a path");

    control.on_goal(0.10, 0.0, 0.0);
    auto inside = control.tick(pose(1.0, 0.0, 0.0, 0.0));
    expect(inside.branch == "goal_tolerance" && inside.publish && inside.linear_x == 0.0 && inside.angular_z == 0.0,
           "goal tolerance publishes zero");
    expect(!inside.planner_called && planner.forward_count == 0 && planner.reset_count == 1, "tolerance resets but does not plan");
    expect(control.planning_finished() && !control.explicit_goal_active() && !control.has_goal(), "tolerance clears the goal");
}

void test_heading_arrive_stop_failure() {
    FakePlanner planner;
    planner.script.command_valid = true;
    planner.script.v = 0.22;
    planner.script.w = -0.11;
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.tick(pose(0.0, 0.0, 0.0, 0.0));
    control.on_goal(0.0, 2.0, 0.0);
    auto turning = control.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(turning.branch == "heading_align" && turning.publish && turning.linear_x == 0.0 && turning.angular_z == 1.0,
           "heading alignment clamps angular speed");
    expect(!turning.planner_called && planner.forward_count == 0 && control.heading_active(), "heading skips planner");

    auto aligned = control.tick(pose(0.2, 0.0, 0.0, 1.4707963267948966));
    expect(aligned.branch == "heading_aligned" && aligned.publish && aligned.linear_x == 0.0 && aligned.angular_z == 0.0,
           "heading exit publishes one zero");
    expect(!aligned.planner_called && !control.heading_active(), "aligned heading still skips planner");

    auto command = control.tick(pose(0.3, 0.0, 0.0, 1.4707963267948966));
    expect(command.branch == "command" && command.publish && command.linear_x == 0.22 && command.angular_z == -0.11,
           "aligned command uses planner velocity");
    expect(command.planner_called && planner.forward_count == 1 && !control.planning_finished(), "command keeps planning");

    planner.script.stop = true;
    planner.script.v = 0.4;
    planner.script.w = 0.3;
    auto stopped = control.tick(pose(0.4, 0.0, 0.0, 1.4707963267948966));
    auto stopped_again = control.tick(pose(0.5, 0.0, 0.0, 1.4707963267948966));
    expect(stopped.branch == "stop" && stopped.linear_x == 0.0 && stopped.angular_z == 0.0, "stop discards solver velocity");
    expect(stopped_again.planner_called && planner.forward_count == 3 && !control.planning_finished(), "stop plans again");

    planner.script.stop = false;
    planner.script.arrive = true;
    planner.script.v = 0.5;
    auto arrived = control.tick(pose(0.6, 0.0, 0.0, 1.4707963267948966));
    auto after = control.tick(pose(0.7, 0.0, 0.0, 1.4707963267948966));
    expect(arrived.branch == "arrive" && arrived.publish && arrived.linear_x == 0.0 && arrived.angular_z == 0.0,
           "arrive publishes zero");
    expect(arrived.planner_called && control.planning_finished() && !control.explicit_goal_active(), "arrive finishes planning");
    expect(after.branch == "no_explicit_goal" && !after.planner_called && planner.forward_count == 4, "next cycle does not plan");
}

void test_solver_failure_and_depth() {
    FakePlanner planner;
    planner.script.command_valid = false;
    planner.script.v = 0.4;
    planner.script.w = -0.2;
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.tick(pose(0.0, 0.0, 0.0, 0.0));
    control.on_goal(2.0, 0.0, 0.0);
    auto failed = control.tick(pose(0.1, 0.0, 0.0, 0.0));
    auto retry = control.tick(pose(0.2, 0.0, 0.0, 0.0));
    expect(failed.branch == "solver_failure" && failed.publish && failed.linear_x == 0.0 && failed.angular_z == 0.0,
           "solver failure publishes zero");
    expect(failed.planner_called && retry.planner_called && planner.forward_count == 2, "failure retries the planner");
    expect(!control.planning_finished() && control.explicit_goal_active(), "failure does not finish planning");

    auto config = navoa::core::limo_launch_config();
    config.use_depth_obstacles = true;
    FakePlanner depth_planner;
    navoa::core::Controller depth(depth_planner, config);
    depth.tick(pose(0.0, 0.0, 0.0, 0.0));
    depth.on_goal(2.0, 0.0, 0.0);
    auto stale = pose(0.1, 0.0, 0.0, 0.0);
    stale.depth_fresh = false;
    auto held = depth.tick(stale);
    expect(held.branch == "depth_stale" && held.publish && held.linear_x == 0.0 && !held.planner_called,
           "stale depth publishes zero");
    expect(depth_planner.forward_count == 0, "stale depth skips planner");
}

void test_known_risk_behavior() {
    FakePlanner planner;
    planner.script.command_valid = true;
    planner.script.v = 0.1;
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.on_goal(2.0, 0.0, 0.0);
    control.tick(pose(0.0, 0.0, 0.0, 0.0));
    auto lost = pose(1.0, 1.0, 0.0, 0.0);
    lost.state_tf_ok = false;
    auto tf = control.tick(lost);
    expect(!tf.publish && tf.branch == "state_tf_failure" && !tf.planner_called, "state TF failure publishes nothing");
    expect(control.has_robot_state() && planner.forward_count == 0, "state TF failure keeps the last state");

    navoa::core::Cloud first;
    first.none = false;
    first.count = 2;
    first.xy = {1.f, 2.f, 3.f, 4.f};
    control.on_scan_cloud(true, false, first);
    navoa::core::Cloud replacement = first;
    replacement.xy = {9.f, 9.f, 8.f, 8.f};
    control.on_scan_cloud(false, false, replacement);
    expect(control.obstacle_count() == 2, "lidar TF failure keeps the previous cloud");
    control.on_scan_cloud(false, true, replacement);
    expect(!control.has_obstacle_cloud() && control.obstacle_count() == 0, "empty scan clears the cloud");

    control.on_external_enable(true, 2.0);
    control.on_external_cmd(0.3, 0.0, 2.0);
    auto forced = control.tick(pose(100.0, 0.0, 0.0, 0.0));
    expect(forced.branch == "external_forced" && forced.linear_x == 0.3 && planner.forward_count == 0,
           "forced external has no timeout");
}

void test_config_override() {
    const std::string yaml =
        "/userdata/app/Robit_SlamNav/NavOA_ws/src/NavOA_ros/example/gazebo_limo/config/NavOA_planner_limo.yaml";
    navoa::config::Overlay missing;
    missing.use_rknn = true;
    missing.dune_rknn = "/tmp/model.rknn";
    auto no_file = navoa::config::resolve_config_file(missing);
    expect(!no_file.ok && no_file.error == "config_file_missing", "missing config_file is rejected");
    missing.config_file = "/tmp/navoa_config_does_not_exist.yaml";
    auto absent = navoa::config::resolve_config_file(missing);
    expect(!absent.ok && absent.error == "config_file_missing", "unreadable config_file is rejected");

    navoa::config::Overlay checkpoint = missing;
    checkpoint.config_file = yaml;
    checkpoint.use_rknn = false;
    auto torch_only = navoa::config::resolve_config_file(checkpoint);
    expect(!torch_only.ok && torch_only.error == "use_rknn_false", "use_rknn false is rejected");

    navoa::config::Overlay launch = checkpoint;
    launch.use_rknn = true;
    launch.has_ref_speed = true;
    launch.ref_speed = 0.5;
    auto with_param = navoa::config::resolve_config_file(launch);
    expect(with_param.ok && with_param.plan.ref_speed == 0.5, "ref_speed 0.5 overrides YAML 1.5");
    expect(with_param.plan.dt == 0.3 && with_param.plan.horizon == 5 && with_param.plan.collision_threshold == -1.0,
           "YAML timing and collision values are loaded");
    expect(with_param.plan.iter_num == 2 && std::fabs(with_param.plan.acce_bound[0] - 0.075) < 1e-9 && with_param.plan.h.size() == 4,
           "PAN defaults and rectangle follow the YAML robot");
    expect(std::fabs(with_param.plan.h[0] - 0.12375f) < 1e-5, "rectangle offset comes from length and width");

    const std::string replaced = R"(receding: 5
step_time: 0.3
ref_speed: 1.5
collision_threshold: -1
robot:
  kinematics: diff
  max_speed: [0.5, 0.8]
  max_acce: [0.25, 0.4]
  length: 0.55
  width: 0.45
ipath:
  interval: 0.09
  waypoints: []
  curve_style: line
  loop: false
adjust:
  q_s: 0.35
  p_u: 2.5
  eta: 15
  d_max: 0.03
  d_min: 0.01
pan:
  iter_num: 99
)";
    navoa::config::Overlay no_speed;
    no_speed.use_rknn = true;
    no_speed.dune_rknn = "/tmp/model.rknn";
    auto dyn_default = navoa::config::resolve_yaml(replaced, no_speed);
    expect(dyn_default.ok && dyn_default.plan.ref_speed == navoa::config::kRefSpeedDefault,
           "missing ref_speed uses dynamic_reconfigure default 0.1");
    expect(dyn_default.plan.iter_num == 2, "YAML pan section is replaced by PAN defaults");
}

void test_button_return_heading_depth_ref() {
    FakePlanner planner;
    planner.script.command_valid = true;
    planner.script.v = 0.2;
    planner.script.ref_s = {0.f, 1.f, 0.f, 0.f, 0.f, 0.f};
    auto config = navoa::core::limo_launch_config();
    config.return_timeout_sec = 5.0;
    navoa::core::Controller plain(planner, config);
    plain.tick(pose(0.0, 0.0, 0.0, 0.0));
    plain.on_goal(2.0, 0.0, 0.0);
    plain.on_goal(0.05, 0.0, 0.0);
    auto reached = plain.tick(pose(1.0, 0.0, 0.0, 0.0));
    const int resets = planner.reset_count;
    auto returned = plain.tick(pose(6.1, 0.0, 0.0, 0.0));
    expect(reached.branch == "goal_tolerance" && returned.branch == "command" && returned.planner_called,
           "timeout returns to the previous goal");
    expect(returned.publish_ref_state && returned.ref_s.size() == 6 && returned.publish_robot_marker,
           "command publishes reference state and robot marker");
    expect(plain.has_goal() && plain.explicit_goal_active() && !plain.planning_finished() && planner.reset_count == resets + 1,
           "return restores planning");

    FakePlanner button_planner;
    button_planner.script.command_valid = true;
    button_planner.script.v = 0.2;
    auto button_config = config;
    button_config.goal_button_enabled = true;
    navoa::core::Controller button(button_planner, button_config);
    button.tick(pose(0.0, 0.0, 0.0, 0.0));
    button.on_goal(2.0, 0.0, 0.0);
    button.on_goal(0.05, 0.0, 0.0);
    button.tick(pose(1.0, 0.0, 0.0, 0.0));
    auto pressed = button.tick(pose(6.1, 0.0, 0.0, 0.0));
    expect(pressed.button.press && pressed.button.arm_release && pressed.button.cancel_release, "timeout arms the release timer");
    expect(pressed.button.release_delay == 0.10 && pressed.button.release_event == 0 && pressed.button.press_event == 1,
           "release delay is 0.10 and the release event is 0");
    expect(pressed.branch == "no_explicit_goal" && !pressed.planner_called && button.goal_button_standing(),
           "button cycle does not return yet");
    auto after_button = button.tick(pose(6.2, 0.0, 0.0, 0.0));
    expect(after_button.branch == "command" && after_button.planner_called && !after_button.button.press,
           "next cycle returns after the button was sent");
    button.on_goal(3.0, 0.0, 0.0);
    auto walked = button.take_button_command();
    expect(walked.press && walked.arm_release && walked.cancel_release && !button.goal_button_standing(),
           "new goal sends the walking button pair");

    FakePlanner waypoints;
    navoa::core::Controller follower(waypoints, navoa::core::limo_launch_config());
    follower.tick(pose(0.0, 0.0, 0.0, 0.4));
    follower.on_waypoints({navoa::core::PathPoint{1.0, 0.0, 1.2, 1.0}});
    expect(waypoints.last_waypoints.size() == 2 && std::fabs(waypoints.last_waypoints[1].yaw - 0.4) < 1e-9,
           "single waypoint reuses the robot yaw");
    follower.on_waypoints({navoa::core::PathPoint{1.0, 0.0, 0.0, 1.0}, navoa::core::PathPoint{1.0, 1.0, 9.0, 1.0}});
    expect(waypoints.last_waypoints.size() == 3 && std::fabs(waypoints.last_waypoints[2].yaw - waypoints.last_waypoints[1].yaw) < 1e-9,
           "last waypoint reuses the previous heading");

    const double yaw90[4] = {0.0, 0.0, std::sqrt(0.5), std::sqrt(0.5)};
    const double translation[3] = {1.0, 2.0, 0.0};
    auto turned = navoa::core::transform_points({{1.f, 0.f, 0.f}}, yaw90, translation);
    expect(turned.size() == 1 && std::fabs(turned[0].x - 1.0) < 1e-5 && std::fabs(turned[0].y - 3.0) < 1e-5,
           "depth quaternion matches the TF rotation");
    auto unique = navoa::core::voxel_unique_xy({{0.01f, 0.01f, 0.f}, {0.02f, 0.02f, 0.f}, {0.06f, 0.f, 0.f}}, 0.05);
    expect(unique.count == 2, "0.05 m voxel keeps the first point in a cell");
    expect(!navoa::core::depth_message_current(10.0, 0.0, 1.5), "zero depth stamp is dropped");
    expect(navoa::core::depth_message_current(10.0, 9.0, 1.5) && !navoa::core::depth_message_current(12.0, 9.0, 1.5),
           "depth age uses the production window");

    FakePlanner depth_planner;
    depth_planner.script.command_valid = true;
    depth_planner.script.v = 0.1;
    auto depth_config = navoa::core::limo_launch_config();
    depth_config.use_depth_obstacles = true;
    navoa::core::Controller depth(depth_planner, depth_config);
    depth.tick(pose(0.0, 0.0, 0.0, 0.0));
    depth.on_goal(2.0, 0.0, 0.0);
    navoa::core::Cloud lidar;
    lidar.none = false;
    lidar.count = 1;
    lidar.xy = {1.f, 2.f};
    navoa::core::Cloud depth_cloud;
    depth_cloud.none = false;
    depth_cloud.count = 1;
    depth_cloud.xy = {3.f, 4.f};
    depth.on_scan_cloud(true, false, lidar);
    depth.on_depth_cloud(depth_cloud);
    auto merged = depth.tick(pose(0.2, 0.0, 0.0, 0.0));
    expect(merged.planner_called && depth_planner.last_points == 2 && depth_planner.last_xy.size() == 4 &&
               depth_planner.last_xy[0] == 1.f && depth_planner.last_xy[1] == 3.f && depth_planner.last_xy[2] == 2.f &&
               depth_planner.last_xy[3] == 4.f,
           "fresh depth is merged after the lidar points");

    planner.script.arrive = true;
    auto arrived = plain.tick(pose(7.0, 0.0, 0.0, 0.0));
    expect(arrived.branch == "arrive" && !arrived.publish_ref_state && !arrived.publish_robot_marker,
           "arrival does not publish reference state");
    auto marker = navoa::core::make_robot_marker(1.0, 2.0, 0.3, 0.55, 0.45, 1.0);
    expect(marker.z == 0.0 && marker.scale_z == 1.0 && marker.scale_x == 0.55 && marker.scale_y == 0.45,
           "robot marker uses marker_z and the rectangle size");
}

void test_visual_branches_and_point_stride() {
    FakePlanner planner;
    planner.script.command_valid = true;
    planner.script.v = 0.2;
    planner.script.ref_s = {9.f, 9.f, 9.f, 9.f, 9.f, 9.f};
    planner.script.plan_ready = true;
    planner.script.opt_s = {0.f, 1.f, 0.f, 0.f, 0.1f, 0.2f};
    planner.script.obstacles_present = true;
    planner.script.dune_xy = {1.f, 2.f, 3.f, 4.f};
    planner.script.nrmp_xy = {5.f, 6.f};
    navoa::core::Controller control(planner, navoa::core::limo_launch_config());
    control.tick(pose(0.0, 0.0, 0.0, 0.0));
    control.on_goal(2.0, 0.0, 0.0);
    auto command = control.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(command.branch == "command" && command.publish_plan && command.opt_s == planner.script.opt_s &&
               command.ref_s == planner.script.ref_s && command.opt_s != command.ref_s,
           "command publishes this cycle's optimized trajectory");
    expect(command.publish_point_markers && command.dune_xy == planner.script.dune_xy &&
               command.nrmp_xy == planner.script.nrmp_xy,
           "command publishes this cycle's obstacle slices");

    planner.script.obstacles_present = false;
    planner.script.dune_xy = {7.f, 8.f};
    planner.script.nrmp_xy = {7.f, 8.f};
    auto clear = control.tick(pose(0.2, 0.0, 0.0, 0.0));
    expect(clear.branch == "command" && clear.publish_plan && clear.publish_point_markers && clear.dune_xy.empty() &&
               clear.nrmp_xy.empty(),
           "a solved cycle without obstacles publishes empty point markers");

    planner.script.stop = true;
    planner.script.obstacles_present = true;
    planner.script.dune_xy = {1.f, 2.f};
    planner.script.nrmp_xy = {3.f, 4.f};
    auto stopped = control.tick(pose(0.3, 0.0, 0.0, 0.0));
    expect(stopped.branch == "stop" && stopped.linear_x == 0.0 && stopped.publish_plan && stopped.publish_point_markers &&
               stopped.opt_s == planner.script.opt_s && stopped.dune_xy.size() == 2,
           "collision stop still publishes the plan and markers");

    planner.script.stop = false;
    planner.script.arrive = true;
    auto arrived = control.tick(pose(0.4, 0.0, 0.0, 0.0));
    expect(arrived.branch == "arrive" && !arrived.publish_plan && !arrived.publish_point_markers && !arrived.publish_ref_state,
           "arrival does not publish the three visual topics");

    FakePlanner failed_planner;
    failed_planner.script.command_valid = false;
    failed_planner.script.v = 0.4;
    failed_planner.script.plan_ready = true;
    failed_planner.script.opt_s = {1.f, 2.f, 3.f, 4.f, 5.f, 6.f};
    failed_planner.script.obstacles_present = true;
    failed_planner.script.dune_xy = {1.f, 2.f};
    navoa::core::Controller failed(failed_planner, navoa::core::limo_launch_config());
    failed.tick(pose(0.0, 0.0, 0.0, 0.0));
    failed.on_goal(2.0, 0.0, 0.0);
    auto failure = failed.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(failure.branch == "solver_failure" && !failure.publish_plan && !failure.publish_point_markers && failure.opt_s.empty(),
           "solver failure does not publish stored visual data");

    FakePlanner heading_planner;
    heading_planner.script.plan_ready = true;
    heading_planner.script.opt_s = {1.f, 1.f, 0.f, 0.f, 0.f, 0.f};
    navoa::core::Controller heading(heading_planner, navoa::core::limo_launch_config());
    heading.tick(pose(0.0, 0.0, 0.0, 0.0));
    heading.on_goal(0.0, 2.0, 0.0);
    auto turning = heading.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(turning.branch == "heading_align" && !turning.planner_called && !turning.publish_plan &&
               !turning.publish_point_markers,
           "heading alignment skips the three visual topics");

    const int frames = 6;
    const int count = 12;
    std::vector<float> packed(static_cast<size_t>(frames * 2 * count), 999.f);
    for (int column = 0; column < count; ++column) {
        packed[static_cast<size_t>(column)] = static_cast<float>(100 + column);
        packed[static_cast<size_t>(count + column)] = static_cast<float>(200 + column);
    }
    std::vector<float> dune;
    std::vector<float> nrmp;
    expect(navoa::core::copy_frame0_xy(packed, frames, count, count, dune) && dune.size() == 24 && dune[0] == 100.f &&
               dune[11] == 111.f && dune[12] == 200.f && dune[23] == 211.f,
           "DUNE keeps every frame-0 point");
    expect(navoa::core::copy_frame0_xy(packed, frames, count, 10, nrmp) && nrmp.size() == 20 && nrmp[0] == 100.f &&
               nrmp[9] == 109.f && nrmp[10] == 200.f && nrmp[19] == 209.f && nrmp[10] != packed[10],
           "NRMP reads ten points with the original count stride");
    std::vector<float> rejected;
    expect(!navoa::core::copy_frame0_xy(packed, frames, count, 13, rejected) && rejected.empty(),
           "a keep past count is rejected");
    packed.pop_back();
    expect(!navoa::core::copy_frame0_xy(packed, frames, count, 10, rejected) && rejected.empty(),
           "a short point buffer is rejected");
}

void test_finite_inputs() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    FakePlanner dropped;
    navoa::core::Controller reject(dropped, navoa::core::limo_launch_config());
    reject.on_goal(nan, 0.0, 0.0);
    auto nan_goal = reject.tick(pose(0.0, 0.0, 0.0, 0.0));
    expect(nan_goal.branch == "no_explicit_goal" && nan_goal.publish && nan_goal.linear_x == 0.0 &&
               nan_goal.angular_z == 0.0 && !nan_goal.planner_called && dropped.forward_count == 0 &&
               dropped.reset_count == 0 && !dropped.has_path() && !reject.has_goal() && !reject.heading_active(),
           "NaN goal is dropped and does not rotate");
    reject.on_goal(inf, 0.0, 0.0);
    reject.on_goal(0.0, -inf, 0.0);
    reject.on_goal(1.0, 0.0, nan);
    expect(dropped.reset_count == 0 && !dropped.has_path() && !reject.has_goal(), "Inf goal and NaN yaw are dropped");

    FakePlanner held;
    held.script.command_valid = true;
    held.script.v = 0.22;
    held.script.w = -0.11;
    navoa::core::Controller keep(held, navoa::core::limo_launch_config());
    keep.tick(pose(0.0, 0.0, 0.0, 0.0));
    keep.on_external_cmd(0.25, -0.4, 0.0);
    keep.on_goal(nan, 2.0, 0.0);
    auto kept = keep.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(kept.branch == "external" && kept.linear_x == 0.25 && kept.angular_z == -0.4 && keep.external_active() &&
               held.forward_count == 0 && held.reset_count == 0,
           "rejected goal keeps the finite external command");

    FakePlanner straight;
    straight.script.command_valid = true;
    straight.script.v = 0.22;
    straight.script.w = -0.11;
    navoa::core::Controller drive(straight, navoa::core::limo_launch_config());
    drive.tick(pose(0.0, 0.0, 0.0, 0.0));
    drive.on_goal(2.0, 0.0, 0.0);
    auto command = drive.tick(pose(0.2, 0.0, 0.0, 0.0));
    expect(command.branch == "command" && command.linear_x == 0.22 && command.angular_z == -0.11 &&
               command.planner_called && !drive.heading_active(),
           "finite straight goal still uses the planner");
    const int resets = straight.reset_count;
    const int forwards = straight.forward_count;
    drive.on_goal(nan, 0.0, 0.0);
    drive.on_goal(inf, 0.0, 0.0);
    auto again = drive.tick(pose(0.3, 0.0, 0.0, 0.0));
    expect(again.branch == "command" && again.linear_x == 0.22 && drive.has_goal() && straight.reset_count == resets &&
               straight.forward_count == forwards + 1,
           "a later illegal goal leaves the finite goal in place");

    drive.on_path({{0.0, 0.0, 0.0, 1.0}, {nan, 1.0, 0.0, 1.0}});
    drive.on_path({{0.0, 0.0, inf, 1.0}});
    drive.on_waypoints({{1.0, nan, 0.0, 1.0}});
    expect(straight.reset_count == resets && drive.external_active() == false, "illegal path and waypoints are not installed");

    FakePlanner turning;
    turning.script.command_valid = true;
    turning.script.v = 0.22;
    navoa::core::Controller spin(turning, navoa::core::limo_launch_config());
    spin.tick(pose(0.0, 0.0, 0.0, 0.0));
    spin.on_goal(0.0, 2.0, 0.0);
    auto left = spin.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(left.branch == "heading_align" && left.linear_x == 0.0 && left.angular_z == 1.0 && spin.heading_active() &&
               turning.forward_count == 0,
           "finite large positive heading still clamps to the limit");
    auto lost = spin.tick(pose(0.2, nan, 0.0, 0.0));
    expect(lost.branch == "state_nonfinite" && lost.publish && lost.linear_x == 0.0 && lost.angular_z == 0.0 &&
               !lost.planner_called && turning.forward_count == 0 && spin.heading_active() && spin.has_robot_state(),
           "NaN robot position publishes zero and does not plan");
    auto resumed = spin.tick(pose(0.3, 0.0, 0.0, 0.0));
    expect(resumed.branch == "heading_align" && resumed.angular_z == 1.0 && turning.forward_count == 0,
           "the next finite pose resumes heading alignment");
    auto lost_yaw = spin.tick(pose(0.4, 0.0, 0.0, nan));
    auto lost_inf = spin.tick(pose(0.5, inf, 0.0, 0.0));
    expect(lost_yaw.branch == "state_nonfinite" && lost_yaw.angular_z == 0.0 && lost_inf.branch == "state_nonfinite" &&
               lost_inf.linear_x == 0.0 && lost_inf.angular_z == 0.0 && turning.forward_count == 0,
           "NaN yaw and Inf position publish zero");

    FakePlanner right_planner;
    right_planner.script.command_valid = true;
    navoa::core::Controller right(right_planner, navoa::core::limo_launch_config());
    right.tick(pose(0.0, 0.0, 0.0, 0.0));
    right.on_goal(0.0, -2.0, 0.0);
    auto negative = right.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(negative.branch == "heading_align" && negative.linear_x == 0.0 && negative.angular_z == -1.0,
           "finite large negative heading clamps to the negative limit");

    const auto wrapped_error = [](double x, double y) {
        constexpr double kPi = 3.14159265358979323846;
        double wrapped = std::fmod(std::atan2(y, x) + kPi, 2.0 * kPi);
        if (wrapped < 0.0) wrapped += 2.0 * kPi;
        return wrapped - kPi;
    };
    FakePlanner boundary;
    boundary.script.command_valid = true;
    boundary.script.v = 0.22;
    boundary.script.w = -0.11;
    auto enter_config = navoa::core::limo_launch_config();
    const double enter_error = wrapped_error(2.0, 1.0);
    enter_config.heading_enter = std::fabs(enter_error);
    navoa::core::Controller edge(boundary, enter_config);
    edge.tick(pose(0.0, 0.0, 0.0, 0.0));
    edge.on_goal(2.0, 1.0, 0.0);
    const double enter_angular = std::max(-enter_config.heading_angular_speed,
                                          std::min(enter_config.heading_angular_speed, enter_config.heading_kp * enter_error));
    auto at_enter = edge.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(at_enter.branch == "heading_align" && std::fabs(at_enter.angular_z - enter_angular) < 1e-12 &&
               edge.heading_active() && boundary.forward_count == 0,
           "error equal to the enter angle starts heading alignment");

    const double below = 0.99;
    FakePlanner inside;
    inside.script.command_valid = true;
    inside.script.v = 0.22;
    inside.script.w = -0.11;
    navoa::core::Controller small(inside, navoa::core::limo_launch_config());
    small.tick(pose(0.0, 0.0, 0.0, 0.0));
    small.on_goal(std::cos(below) * 2.0, std::sin(below) * 2.0, 0.0);
    auto under = small.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(under.branch == "command" && under.linear_x == 0.22 && under.angular_z == -0.11 && !small.heading_active() &&
               inside.forward_count == 1,
           "error below the enter angle still plans");

    FakePlanner near;
    near.script.command_valid = true;
    near.script.v = 0.22;
    navoa::core::Controller close(near, navoa::core::limo_launch_config());
    close.tick(pose(0.0, 0.0, 0.0, 0.0));
    close.on_goal(0.0, 0.25, 0.0);
    auto nearby = close.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(nearby.branch == "command" && !close.heading_active() && near.forward_count == 1,
           "a large angle inside the minimum distance still plans");

    auto proportional_config = navoa::core::limo_launch_config();
    proportional_config.heading_kp = 0.4;
    proportional_config.heading_enter = 0.2;
    FakePlanner scaled;
    navoa::core::Controller mild(scaled, proportional_config);
    mild.tick(pose(0.0, 0.0, 0.0, 0.0));
    mild.on_goal(2.0, 1.0, 0.0);
    const double expected_angular = 0.4 * wrapped_error(2.0, 1.0);
    auto partial = mild.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(partial.branch == "heading_align" && partial.linear_x == 0.0 &&
               std::fabs(partial.angular_z - expected_angular) < 1e-12 && std::fabs(partial.angular_z) < 1.0,
           "a finite heading inside the limit keeps kp times the error");

    FakePlanner paths;
    paths.script.command_valid = true;
    paths.script.v = 0.22;
    paths.script.w = -0.11;
    navoa::core::Controller route(paths, navoa::core::limo_launch_config());
    route.tick(pose(0.0, 0.0, 0.0, 0.0));
    route.on_path({{0.0, 0.0, 0.0, 1.0}, {1.0, 0.0, 0.0, 1.0}});
    auto followed = route.tick(pose(0.1, 0.0, 0.0, 0.0));
    const int path_resets = paths.reset_count;
    route.on_path({{0.0, 0.0, 0.0, 1.0}, {nan, 0.0, 0.0, 1.0}});
    route.on_waypoints({{1.0, 0.0, inf, 1.0}});
    expect(followed.branch == "command" && paths.has_path() && paths.reset_count == path_resets &&
               paths.forward_count == 1,
           "a finite path is followed and illegal points do not replace it");

    FakePlanner remote;
    navoa::core::Controller teleop(remote, navoa::core::limo_launch_config());
    teleop.on_external_cmd(nan, 1.0, 0.0);
    teleop.on_external_cmd(0.2, inf, 0.0);
    auto idle = teleop.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(idle.branch == "no_explicit_goal" && idle.linear_x == 0.0 && idle.angular_z == 0.0 && !teleop.external_active(),
           "a non-finite external command does not start external control");
    teleop.on_external_cmd(0.25, -0.4, 0.2);
    auto live = teleop.tick(pose(0.3, 0.0, 0.0, 0.0));
    teleop.on_external_cmd(nan, 0.0, 0.4);
    teleop.on_external_cmd(inf, -inf, 0.5);
    auto unchanged = teleop.tick(pose(0.6, nan, 0.0, nan));
    expect(live.branch == "external" && live.linear_x == 0.25 && live.angular_z == -0.4 &&
               unchanged.branch == "external" && unchanged.linear_x == 0.25 && unchanged.angular_z == -0.4,
           "NaN and Inf external samples do not replace a finite command");

    FakePlanner forced_planner;
    navoa::core::Controller forced(forced_planner, navoa::core::limo_launch_config());
    forced.on_external_enable(true, 0.0);
    forced.on_external_cmd(nan, 3.0, 0.0);
    auto forced_zero = forced.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(forced_zero.branch == "external_forced" && forced_zero.publish && forced_zero.linear_x == 0.0 &&
               forced_zero.angular_z == 0.0 && std::isfinite(forced_zero.linear_x) && std::isfinite(forced_zero.angular_z),
           "forced mode without a finite command publishes zero");

    FakePlanner bad_output;
    bad_output.script.command_valid = true;
    bad_output.script.v = nan;
    bad_output.script.w = inf;
    navoa::core::Controller gate(bad_output, navoa::core::limo_launch_config());
    gate.tick(pose(0.0, 0.0, 0.0, 0.0));
    gate.on_goal(2.0, 0.0, 0.0);
    auto sanitized = gate.tick(pose(0.1, 0.0, 0.0, 0.0));
    expect(sanitized.branch == "nonfinite_velocity" && sanitized.publish && sanitized.linear_x == 0.0 &&
               sanitized.angular_z == 0.0 && sanitized.planner_called,
           "a non-finite planner command is published as zero");
}

}  // namespace

int main() {
    test_external();
    test_goal_and_path();
    test_heading_arrive_stop_failure();
    test_solver_failure_and_depth();
    test_known_risk_behavior();
    test_config_override();
    test_button_return_heading_depth_ref();
    test_visual_branches_and_point_stride();
    test_finite_inputs();
    std::cout << "KNOWN_RISKS state TF failure does not publish; lidar TF failure keeps the old cloud; "
                 "forced external has no timeout; vel_filter still publishes only one timeout zero. "
                 "These assertions preserve that behavior. They are not downstream control-chain acceptance.\n";
    std::cout << "VISUAL /NavOA_plan /dune_point_markers /nrmp_point_markers are filled from this cycle only. "
                 "Reference state is not the optimized plan. This test did not start a ROS master or the node.\n";
    if (g_failures != 0) {
        std::cout << "FAILED " << g_failures << "\n";
        return 1;
    }
    std::cout << "ALL_PASS\n";
    return 0;
}
