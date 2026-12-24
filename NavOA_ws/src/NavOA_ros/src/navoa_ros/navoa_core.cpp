/*
Control decisions from the production NavOA_core loop. GPL-3.0-or-later,
because the branch order comes from NavOA_core.py.
*/
#include "navoa_core.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

namespace navoa {
namespace core {
namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_pi(double angle) {
    const double turn = 2.0 * kPi;
    double wrapped = std::fmod(angle + kPi, turn);
    if (wrapped < 0.0) wrapped += turn;
    return wrapped - kPi;
}

bool different_goal(double ax, double ay, double ayaw, double bx, double by, double byaw) {
    return std::fabs(ax - bx) > 1e-6 || std::fabs(ay - by) > 1e-6 || std::fabs(ayaw - byaw) > 1e-6;
}

bool finite_pose(double x, double y, double yaw) {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);
}

bool finite_path(const std::vector<PathPoint>& path) {
    for (const PathPoint& point : path) {
        if (!finite_pose(point.x, point.y, point.yaw)) return false;
    }
    return true;
}

}  // namespace

Controller::Controller(PlanningBackend& backend, CoreConfig config)
    : backend_(backend), config_(config) {
    backend_.set_reference_speed(config_.ref_speed);
}

void Controller::release_external() {
    if (!external_forced_ && !external_active_) return;
    external_forced_ = false;
    external_active_ = false;
    external_v_ = 0.0;
    external_w_ = 0.0;
}

void Controller::remember_goal(double x, double y, double yaw) {
    if (has_goal_ && different_goal(goal_x_, goal_y_, goal_yaw_, x, y, yaw)) {
        previous_x_ = goal_x_;
        previous_y_ = goal_y_;
        previous_yaw_ = goal_yaw_;
        has_previous_goal_ = true;
    }
    goal_x_ = x;
    goal_y_ = y;
    goal_yaw_ = yaw;
    has_goal_ = true;
    explicit_goal_ = true;
    goal_reached_valid_ = false;
    button_sent_ = false;
}

void Controller::install_goal_path() {
    const double start[3] = {state_x_, state_y_, state_yaw_};
    const double goal[3] = {goal_x_, goal_y_, goal_yaw_};
    backend_.update_initial_path_from_goal(start, goal);
    backend_.reset();
    heading_active_ = false;
    heading_goal_changed_ = true;
    heading_angular_z_ = 0.0;
    heading_last_time_ = 0.0;
    planning_finished_ = false;
    waypoint_count_ = 2;
}

Decision Controller::publish_external(const std::string& branch) const {
    Decision decision;
    decision.publish = true;
    decision.linear_x = external_v_;
    decision.angular_z = external_w_;
    decision.branch = branch;
    return decision;
}

Decision Controller::publish_zero(const std::string& branch) const {
    Decision decision;
    decision.publish = true;
    decision.branch = branch;
    return decision;
}

Decision Controller::finish(Decision decision) const {
    if (!decision.publish) return decision;
    if (std::isfinite(decision.linear_x) && std::isfinite(decision.angular_z)) return decision;
    decision.linear_x = 0.0;
    decision.angular_z = 0.0;
    decision.branch = "nonfinite_velocity";
    return decision;
}

void Controller::queue_walk_button() {
    if (!config_.goal_button_enabled || !button_standing_) return;
    button_standing_ = false;
    button_sent_ = false;
    pending_button_ = ButtonCommand{};
    pending_button_.press = true;
    pending_button_.cancel_release = true;
    pending_button_.arm_release = config_.button_send_release;
    pending_button_.id = config_.button_id;
    pending_button_.press_event = config_.button_press_event;
    pending_button_.release_event = config_.button_release_event;
    pending_button_.release_delay = config_.button_release_delay;
}

void Controller::on_goal(double x, double y, double yaw) {
    /* Python stores the pose anyway. A non-finite pose is dropped so it cannot
       replace the current goal, release external control, or build a path. */
    if (!finite_pose(x, y, yaw)) return;
    release_external();
    queue_walk_button();
    remember_goal(x, y, yaw);
    if (!has_state_ || !finite_pose(state_x_, state_y_, state_yaw_)) return;
    install_goal_path();
}

void Controller::on_path(const std::vector<PathPoint>& path) {
    if (path.empty() || !finite_path(path)) return;
    if (backend_.has_path() && !config_.refresh_initial_path) return;
    backend_.set_initial_path(path);
    backend_.reset();
    planning_finished_ = false;
    explicit_goal_ = true;
    button_sent_ = false;
}

void Controller::on_waypoints(const std::vector<PathPoint>& waypoints) {
    /* Same rejection as a goal: do not release external control for a bad sample. */
    if (!finite_path(waypoints)) return;
    release_external();
    queue_walk_button();
    if (!has_state_ || waypoints.empty() || !finite_pose(state_x_, state_y_, state_yaw_)) return;
    std::vector<PathPoint> full;
    full.push_back(PathPoint{state_x_, state_y_, state_yaw_, 1.0});
    for (size_t i = 0; i < waypoints.size(); ++i) {
        PathPoint point = waypoints[i];
        point.gear = 1.0;
        if (!config_.include_initial_path_direction) {
            if (i + 1 < waypoints.size()) {
                const double dx = waypoints[i + 1].x - point.x;
                const double dy = waypoints[i + 1].y - point.y;
                point.yaw = std::atan2(dy, dx);
            } else {
                point.yaw = full.back().yaw;
            }
        }
        full.push_back(point);
    }
    if (!finite_path(full)) return;
    if (backend_.has_path() && !config_.refresh_initial_path) return;
    backend_.update_initial_path_from_waypoints(full);
    backend_.reset();
    planning_finished_ = false;
    explicit_goal_ = true;
    button_sent_ = false;
    waypoint_count_ = static_cast<int>(full.size());
}

void Controller::on_external_cmd(double linear_x, double angular_z, double now_sec) {
    /* Python forwards the Twist unchanged. A non-finite sample is ignored, so it
       cannot replace a finite command or start external control. */
    if (!std::isfinite(linear_x) || !std::isfinite(angular_z)) return;
    external_v_ = linear_x;
    external_w_ = angular_z;
    external_last_sec_ = now_sec;
    external_last_valid_ = true;
    external_active_ = true;
}

void Controller::on_external_enable(bool enabled, double now_sec) {
    if (enabled) {
        external_forced_ = true;
        external_active_ = true;
        return;
    }
    external_forced_ = false;
    if (!external_last_valid_ || (now_sec - external_last_sec_) > config_.external_timeout_sec) {
        external_active_ = false;
    }
}

ButtonCommand Controller::take_button_command() {
    const ButtonCommand command = pending_button_;
    pending_button_ = ButtonCommand{};
    return command;
}

void Controller::on_depth_cloud(const Cloud& cloud) { depth_cloud_ = cloud; }

void Controller::on_scan_cloud(bool tf_ok, bool empty, const Cloud& cloud) {
    if (!has_state_) return;
    if (empty) {
        cloud_ = Cloud{};
        return;
    }
    if (!tf_ok) return;
    cloud_ = cloud;
    cloud_.none = cloud.count <= 0 || cloud.xy.empty();
}

Decision Controller::tick(const TickInput& input) {
    Decision decision;
    if (!input.state_tf_ok) {
        decision.branch = "state_tf_failure";
        return decision;
    }
    /* External control does not use the pose. A finite external command still
       wins when this sample is non-finite. The bad pose itself is not stored. */
    const auto external_decision = [&](Decision& out) -> bool {
        if (external_forced_) {
            out = finish(publish_external("external_forced"));
            return true;
        }
        if (!external_active_) return false;
        const bool timed_out =
            !external_last_valid_ || (input.now_sec - external_last_sec_) > config_.external_timeout_sec;
        if (timed_out) {
            external_active_ = false;
            return false;
        }
        out = finish(publish_external("external"));
        return true;
    };
    if (!finite_pose(input.x, input.y, input.yaw)) {
        if (external_decision(decision)) return decision;
        /* Python would store this pose and could rotate at the angular limit.
           Publish zero and leave the last finite pose in place. */
        return finish(publish_zero("state_nonfinite"));
    }
    has_state_ = true;
    state_x_ = input.x;
    state_y_ = input.y;
    state_yaw_ = input.yaw;

    if (external_decision(decision)) return decision;
    if (has_goal_ && !finite_pose(goal_x_, goal_y_, goal_yaw_)) return finish(publish_zero("nonfinite_goal"));

    if (has_goal_ && !planning_finished_) {
        const double distance = std::hypot(goal_x_ - state_x_, goal_y_ - state_y_);
        if (std::isfinite(distance) && distance <= config_.goal_tolerance) {
            decision = publish_zero("goal_tolerance");
            goal_reached_valid_ = true;
            goal_reached_sec_ = input.now_sec;
            button_sent_ = false;
            has_goal_ = false;
            explicit_goal_ = false;
            planning_finished_ = true;
            return finish(decision);
        }
    }

    ButtonCommand timeout_button;
    if (planning_finished_ && goal_reached_valid_ &&
        (input.now_sec - goal_reached_sec_) > config_.return_timeout_sec) {
        if (config_.goal_button_enabled && !button_sent_) {
            timeout_button.press = true;
            timeout_button.cancel_release = true;
            timeout_button.arm_release = config_.button_send_release;
            timeout_button.id = config_.button_id;
            timeout_button.press_event = config_.button_press_event;
            timeout_button.release_event = config_.button_release_event;
            timeout_button.release_delay = config_.button_release_delay;
            button_sent_ = true;
            button_standing_ = true;
        } else if (config_.return_to_previous_goal && has_previous_goal_) {
            goal_x_ = previous_x_;
            goal_y_ = previous_y_;
            goal_yaw_ = previous_yaw_;
            has_goal_ = true;
            install_goal_path();
            explicit_goal_ = true;
            goal_reached_valid_ = false;
            button_sent_ = false;
        }
    }

    if (config_.require_explicit_goal && !explicit_goal_) {
        decision = publish_zero("no_explicit_goal");
        decision.button = timeout_button;
        return finish(decision);
    }

    if (!backend_.has_path() || planning_finished_) {
        decision = publish_zero("no_path");
        decision.button = timeout_button;
        return finish(decision);
    }

    if (config_.use_depth_obstacles && !input.depth_fresh) {
        decision = publish_zero("depth_stale");
        decision.button = timeout_button;
        return finish(decision);
    }

    if (config_.heading_enabled && has_goal_ && config_.heading_angular_speed > 0.0) {
        const double dx = goal_x_ - state_x_;
        const double dy = goal_y_ - state_y_;
        const double distance = std::hypot(dx, dy);
        if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(distance)) {
            return finish(publish_zero("nonfinite_heading"));
        }
        if (distance <= config_.heading_min_distance) {
            heading_active_ = false;
        } else {
            const double yaw_error = wrap_pi(std::atan2(dy, dx) - state_yaw_);
            const double abs_error = std::fabs(yaw_error);
            if (!std::isfinite(yaw_error) || !std::isfinite(abs_error)) {
                heading_active_ = false;
                return finish(publish_zero("nonfinite_heading"));
            }
            if (heading_active_) {
                if (abs_error <= config_.heading_exit) {
                    heading_active_ = false;
                    heading_angular_z_ = 0.0;
                    return finish(publish_zero("heading_aligned"));
                }
            } else if (heading_goal_changed_ && abs_error >= config_.heading_enter) {
                heading_active_ = true;
                heading_goal_changed_ = false;
                heading_angular_z_ = 0.0;
                heading_last_time_ = 0.0;
            }
            if (heading_active_) {
                const double limit = config_.heading_angular_speed;
                const double target = std::max(-limit, std::min(limit, config_.heading_kp * yaw_error));
                // Smooth in-place turn: rate-limit angular velocity to avoid jerk.
                double angular = target;
                if (config_.heading_angular_accel > 0.0) {
                    double dt = 0.02;
                    if (heading_last_time_ > 0.0) {
                        dt = std::max(0.0, std::min(0.2, input.now_sec - heading_last_time_));
                    }
                    const double max_delta = config_.heading_angular_accel * dt;
                    angular = heading_angular_z_ +
                              std::max(-max_delta, std::min(max_delta, target - heading_angular_z_));
                }
                heading_angular_z_ = angular;
                heading_last_time_ = input.now_sec;
                decision.publish = true;
                decision.linear_x = 0.0;
                decision.angular_z = angular;
                decision.branch = "heading_align";
                return finish(decision);
            }
        }
    }

    decision.include_initial_path = true;
    decision.planner_called = true;
    PlanResult planned;
    try {
        const double state[3] = {state_x_, state_y_, state_yaw_};
        const Cloud obstacles = config_.use_depth_obstacles ? merge_clouds(cloud_, depth_cloud_) : cloud_;
        planned = backend_.forward(state, obstacles);
    } catch (const std::exception&) {
        decision.publish = true;
        decision.branch = "planner_exception";
        return finish(decision);
    }

    if (planned.arrive) {
        decision.publish = true;
        decision.branch = "arrive";
        goal_reached_valid_ = true;
        goal_reached_sec_ = input.now_sec;
        button_sent_ = false;
        has_goal_ = false;
        explicit_goal_ = false;
        planning_finished_ = true;
        return finish(decision);
    }
    if (!planned.command_valid) {
        decision.publish = true;
        decision.branch = "solver_failure";
        return finish(decision);
    }
    if (planned.stop) {
        decision.publish = true;
        decision.branch = "stop";
        fill_tracking(decision, planned);
        return finish(decision);
    }
    decision.publish = true;
    decision.linear_x = planned.v;
    decision.angular_z = planned.w;
    decision.branch = "command";
    fill_tracking(decision, planned);
    return finish(decision);
}

void Controller::fill_tracking(Decision& decision, const PlanResult& planned) const {
    decision.publish_ref_state = !planned.ref_s.empty();
    decision.ref_s = planned.ref_s;
    decision.publish_plan = planned.plan_ready && !planned.opt_s.empty();
    decision.opt_s = decision.publish_plan ? planned.opt_s : std::vector<float>{};
    decision.publish_point_markers = planned.plan_ready;
    if (planned.plan_ready && planned.obstacles_present) {
        decision.dune_xy = planned.dune_xy;
        decision.nrmp_xy = planned.nrmp_xy;
    }
    decision.publish_robot_marker = true;
    decision.marker_x = state_x_;
    decision.marker_y = state_y_;
    decision.marker_yaw = state_yaw_;
}

bool Controller::has_robot_state() const { return has_state_; }
bool Controller::planning_finished() const { return planning_finished_; }
bool Controller::explicit_goal_active() const { return explicit_goal_; }
bool Controller::heading_active() const { return heading_active_; }
bool Controller::external_forced() const { return external_forced_; }
bool Controller::external_active() const { return external_active_; }
bool Controller::has_obstacle_cloud() const { return !cloud_.none && cloud_.count > 0; }
int Controller::obstacle_count() const { return cloud_.none ? 0 : cloud_.count; }
bool Controller::has_goal() const { return has_goal_; }
bool Controller::goal_button_standing() const { return button_standing_; }

bool depth_message_current(double now_sec, double stamp_sec, double timeout_sec) {
    if (stamp_sec == 0.0) return false;
    const double age = now_sec - stamp_sec;
    return age >= -0.1 && age <= timeout_sec;
}

std::vector<Xyz> transform_points(const std::vector<Xyz>& points, const double quaternion_xyzw[4],
                                  const double translation[3]) {
    double q[4] = {quaternion_xyzw[0], quaternion_xyzw[1], quaternion_xyzw[2], quaternion_xyzw[3]};
    const double norm = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    std::vector<Xyz> transformed;
    transformed.reserve(points.size());
    if (norm < 1e-12) {
        for (const Xyz& point : points) {
            transformed.push_back(Xyz{static_cast<float>(point.x + translation[0]),
                                      static_cast<float>(point.y + translation[1]),
                                      static_cast<float>(point.z + translation[2])});
        }
        return transformed;
    }
    const double scale = std::sqrt(2.0 / norm);
    for (double& value : q) value *= scale;
    double outer[4][4];
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) outer[row][column] = q[row] * q[column];
    }
    const double r00 = 1.0 - outer[1][1] - outer[2][2];
    const double r01 = outer[0][1] - outer[2][3];
    const double r02 = outer[0][2] + outer[1][3];
    const double r10 = outer[0][1] + outer[2][3];
    const double r11 = 1.0 - outer[0][0] - outer[2][2];
    const double r12 = outer[1][2] - outer[0][3];
    const double r20 = outer[0][2] - outer[1][3];
    const double r21 = outer[1][2] + outer[0][3];
    const double r22 = 1.0 - outer[0][0] - outer[1][1];
    for (const Xyz& point : points) {
        transformed.push_back(Xyz{
            static_cast<float>(r00 * point.x + r01 * point.y + r02 * point.z + translation[0]),
            static_cast<float>(r10 * point.x + r11 * point.y + r12 * point.z + translation[1]),
            static_cast<float>(r20 * point.x + r21 * point.y + r22 * point.z + translation[2])});
    }
    return transformed;
}

Cloud voxel_unique_xy(const std::vector<Xyz>& world, double voxel) {
    Cloud cloud;
    std::vector<std::pair<long long, long long>> seen;
    std::vector<float> xs;
    std::vector<float> ys;
    for (const Xyz& point : world) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        const long long ix = static_cast<long long>(std::floor(point.x / voxel));
        const long long iy = static_cast<long long>(std::floor(point.y / voxel));
        bool duplicate = false;
        for (const auto& key : seen) {
            if (key.first == ix && key.second == iy) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) continue;
        seen.push_back({ix, iy});
        xs.push_back(point.x);
        ys.push_back(point.y);
    }
    cloud.count = static_cast<int>(xs.size());
    cloud.none = cloud.count == 0;
    cloud.xy.resize(xs.size() * 2);
    for (size_t i = 0; i < xs.size(); ++i) {
        cloud.xy[i] = xs[i];
        cloud.xy[xs.size() + i] = ys[i];
    }
    return cloud;
}

Cloud merge_clouds(const Cloud& lidar, const Cloud& depth) {
    const bool use_lidar = !lidar.none && lidar.count > 0 && lidar.xy.size() >= static_cast<size_t>(2 * lidar.count);
    const bool use_depth = !depth.none && depth.count > 0 && depth.xy.size() >= static_cast<size_t>(2 * depth.count);
    if (!use_lidar && !use_depth) return {};
    if (use_lidar && !use_depth) return lidar;
    if (!use_lidar && use_depth) return depth;
    Cloud merged;
    merged.none = false;
    merged.count = lidar.count + depth.count;
    merged.xy.resize(static_cast<size_t>(2 * merged.count));
    for (int i = 0; i < lidar.count; ++i) {
        merged.xy[static_cast<size_t>(i)] = lidar.xy[static_cast<size_t>(i)];
        merged.xy[static_cast<size_t>(merged.count + i)] = lidar.xy[static_cast<size_t>(lidar.count + i)];
    }
    for (int i = 0; i < depth.count; ++i) {
        merged.xy[static_cast<size_t>(lidar.count + i)] = depth.xy[static_cast<size_t>(i)];
        merged.xy[static_cast<size_t>(merged.count + lidar.count + i)] = depth.xy[static_cast<size_t>(depth.count + i)];
    }
    return merged;
}

RobotMarker make_robot_marker(double x, double y, double yaw, double length, double width, double marker_z) {
    RobotMarker marker;
    marker.x = x;
    marker.y = y;
    marker.z = 0.0;
    marker.yaw = yaw;
    marker.scale_x = length;
    marker.scale_y = width;
    marker.scale_z = marker_z;
    return marker;
}

}  // namespace core
}  // namespace navoa
