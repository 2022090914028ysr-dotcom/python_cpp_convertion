#include "marl_mapping/exploration_logic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace exploration_logic {
namespace {

void insert_unique(std::vector<frontier_core::GridPoint>& points, int x, int y) {
    for (const auto& point : points) {
        if (point.x == x && point.y == y) return;
    }
    points.push_back(frontier_core::GridPoint{x, y});
}

bool contains_point(const std::vector<frontier_core::GridPoint>& points, int x, int y) {
    for (const auto& point : points) {
        if (point.x == x && point.y == y) return true;
    }
    return false;
}

int trunc_toward_zero(double value) {
    return static_cast<int>(value);
}

long round_half_even(double value) {
    const double down = std::floor(value);
    const double fraction = value - down;
    const long base = static_cast<long>(down);
    if (fraction > 0.5) return base + 1;
    if (fraction < 0.5) return base;
    if ((base % 2) == 0) return base;
    return base + 1;
}

std::string format_duration(const std::optional<double>& seconds) {
    if (!seconds || !std::isfinite(*seconds) || *seconds < 0.0) return "--:--:--";
    long total = round_half_even(*seconds);
    if (total < 0) total = 0;
    const long days = total / 86400;
    long remainder = total % 86400;
    const long hours = remainder / 3600;
    remainder %= 3600;
    const long minutes = remainder / 60;
    const long secs = remainder % 60;
    char buffer[32];
    if (days > 0) {
        std::snprintf(buffer, sizeof(buffer), "%ldd %02ld:%02ld:%02ld",
                      days, hours, minutes, secs);
    } else {
        std::snprintf(buffer, sizeof(buffer), "%02ld:%02ld:%02ld",
                      hours, minutes, secs);
    }
    return buffer;
}

}  // namespace

ExplorationLogic::ExplorationLogic(Params params) : params_(std::move(params)) {}

void ExplorationLogic::emit(Action action) { actions_.push_back(std::move(action)); }

void ExplorationLogic::set_map(const frontier_core::ClassifiedMap& map) {
    map_ = map;
    has_map_ = true;
    explored_ratio_ = map.explored_ratio;
}

void ExplorationLogic::set_pose(bool available, frontier_core::WorldPoint pose) {
    has_pose_ = available;
    pose_ = pose;
}

void ExplorationLogic::set_frontier_reset_count(int count) { reset_count_ = count; }

void ExplorationLogic::on_plan(int pose_count) {
    // exploration_node.py plan_callback. An empty plan does not cancel and
    // does not select a replacement until a later exploration_loop tick.
    if (!params_.plan_watch_enabled) return;
    if (!has_goal_) {
        plan_empty_count_ = 0;
        return;
    }
    if (pose_count <= 0) {
        plan_empty_count_ += 1;
        if (plan_empty_count_ >= params_.plan_empty_threshold) {
            if (has_last_grid_) insert_unique(failed_, last_grid_.x, last_grid_.y);
            has_goal_ = false;
            goal_sent_time_.reset();
            plan_empty_count_ = 0;
        }
    } else {
        plan_empty_count_ = 0;
    }
}

void ExplorationLogic::begin_map_wait(double now_sec) {
    stored_state_ = "WAITING_MAP";
    map_wait_armed_ = true;
    map_wait_origin_ = now_sec;
    publish_progress(now_sec);
}

bool ExplorationLogic::map_wait_should_start(double now_sec) const {
    if (has_map_) {
        for (const auto cell : map_.explored) {
            if (cell > 0) return true;
        }
    }
    if (!map_wait_armed_) return false;
    // Strict greater than, matching `rospy.Time.now() > t0`.
    return now_sec > map_wait_origin_ + params_.map_wait_timeout;
}

void ExplorationLogic::begin_nav_wait(double now_sec) {
    stored_state_ = "STARTING";
    publish_progress(now_sec);
}

void ExplorationLogic::finish_nav_wait(double now_sec) {
    exploring_ = true;
    stored_state_ = "SELECTING_GOAL";
    exploration_start_time_ = now_sec;
    progress_samples_.clear();
    eta_seconds_.reset();
    step_count_ = 0;
    publish_progress(now_sec);
}

void ExplorationLogic::start(double now_sec) {
    begin_nav_wait(now_sec);
    finish_nav_wait(now_sec + params_.nav_stack_wait);
}

void ExplorationLogic::reproject_metadata(const frontier_core::MapInfo& next) {
    if (!has_map_ || map_.info.width <= 0 || map_.info.resolution <= 0.0 ||
        next.resolution <= 0.0) {
        return;
    }
    const frontier_core::MapInfo& old = map_.info;
    const bool changed = old.width != next.width || old.height != next.height ||
                         std::abs(old.resolution - next.resolution) > 1e-9 ||
                         std::abs(old.origin_x - next.origin_x) > 1e-9 ||
                         std::abs(old.origin_y - next.origin_y) > 1e-9;
    if (!changed) return;

    frontier_core::ReprojectState state;
    state.visited = visited_;
    state.failed = failed_;
    state.loop_visited = loop_visited_now_;
    state.has_last_world = has_last_world_;
    state.last_world = last_world_;
    state.has_last_grid = has_last_grid_;
    state.last_grid = last_grid_;
    const std::vector<HistoryPoint> previous = history_;
    for (const HistoryPoint& item : previous) {
        frontier_core::HistoryPoint point;
        point.wx = item.wx;
        point.wy = item.wy;
        point.gx = item.gx;
        point.gy = item.gy;
        state.history.push_back(point);
    }
    if (!frontier_core::reproject_grid_state(
            old.origin_x, old.origin_y, old.resolution, next.origin_x, next.origin_y,
            next.resolution, next.width, next.height, state)) {
        return;
    }
    visited_ = std::move(state.visited);
    failed_ = std::move(state.failed);
    loop_visited_now_ = std::move(state.loop_visited);
    has_last_grid_ = state.has_last_grid;
    last_grid_ = state.last_grid;
    history_.clear();
    std::size_t cursor = 0;
    for (const frontier_core::HistoryPoint& kept : state.history) {
        while (cursor < previous.size() &&
               (previous[cursor].wx != kept.wx || previous[cursor].wy != kept.wy)) {
            ++cursor;
        }
        HistoryPoint point;
        point.wx = kept.wx;
        point.wy = kept.wy;
        point.gx = kept.gx;
        point.gy = kept.gy;
        point.time = cursor < previous.size() ? previous[cursor].time : 0.0;
        if (cursor < previous.size()) ++cursor;
        history_.push_back(point);
    }
}

void ExplorationLogic::tick(double now_sec) {
    if (!exploring_) return;

    // Checked before the active goal. Equality stops.
    if (step_count_ >= params_.max_steps) {
        stop(now_sec);
        return;
    }
    if (explored_ratio_ >= params_.exploration_target_ratio) {
        stop(now_sec);
        return;
    }

    if (has_goal_) {
        // Missing TF skips the whole goal check, including timeout.
        if (!has_pose_) {
            Action wait;
            wait.kind = ActionKind::Wait;
            wait.text = "pose";
            emit(wait);
            return;
        }

        if (!loop_phase_ &&
            (!last_frontier_update_ ||
             (now_sec - *last_frontier_update_) >= params_.frontier_update_interval)) {
            last_frontier_update_ = now_sec;
            if (has_last_grid_ && has_map_) {
                const auto frontiers = frontier_core::detect_frontiers(
                    map_.obstacle, map_.explored, map_.info.width, map_.info.height,
                    params_.min_frontier_size,
                    map_.free_mask.empty() ? nullptr : &map_.free_mask);
                const double radius = params_.goal_check_radius;
                bool still_exists = false;
                for (const auto& cluster : frontiers) {
                    const double dx = static_cast<double>(cluster.cx - last_grid_.x);
                    const double dy = static_cast<double>(cluster.cy - last_grid_.y);
                    if (dx * dx + dy * dy <= radius * radius) {
                        still_exists = true;
                        break;
                    }
                }
                if (!still_exists) {
                    has_goal_ = false;
                    goal_sent_time_.reset();
                    insert_unique(visited_, last_grid_.x, last_grid_.y);
                    // Fall through to selection. Not marked failed.
                }
            }
        }

        if (has_goal_) {
            const double distance = std::hypot(pose_.x - goal_world_.x,
                                               pose_.y - goal_world_.y);
            const double elapsed = goal_sent_time_ ? (now_sec - *goal_sent_time_) : 0.0;
            // Strict less than the tolerance.
            if (distance < params_.goal_tolerance) {
                has_goal_ = false;
                goal_sent_time_.reset();
                if (has_last_grid_ && has_last_world_) {
                    insert_unique(visited_, last_grid_.x, last_grid_.y);
                    add_history(last_world_, last_grid_, now_sec);
                }
                reset_count_ = 0;
                post_reach_time_ = now_sec;
                return;
            }
            // Strict greater than the timeout. Equality keeps moving.
            if (elapsed > params_.goal_timeout) {
                has_goal_ = false;
                goal_sent_time_.reset();
                if (has_last_grid_) {
                    insert_unique(visited_, last_grid_.x, last_grid_.y);
                    insert_unique(failed_, last_grid_.x, last_grid_.y);
                }
                return;
            }
            Action wait;
            wait.kind = ActionKind::Wait;
            wait.text = "navigating";
            emit(wait);
            return;
        }
    }

    if (post_reach_time_) {
        // Strict less than the wait. Equality continues to selection.
        if ((now_sec - *post_reach_time_) < params_.post_reach_wait) {
            Action wait;
            wait.kind = ActionKind::Wait;
            wait.text = "post_reach";
            emit(wait);
            return;
        }
        post_reach_time_.reset();
    }

    if (params_.enable_region_filter && params_.region_shape_mode == "polygon" &&
        !map_.region_active) {
        Action wait;
        wait.kind = ActionKind::Wait;
        wait.text = "region";
        emit(wait);
        return;
    }

    // Python detect_frontiers raises when the map is missing. Do not turn
    // that into a no-frontier timeout. Reported separately.
    if (!has_map_) {
        Action wait;
        wait.kind = ActionKind::Wait;
        wait.text = "no_map";
        emit(wait);
        return;
    }

    const auto goal = select_frontier();
    if (!goal) {
        handle_no_goal(now_sec);
        return;
    }

    stuck_since_.reset();
    no_frontier_since_.reset();
    if (loop_phase_) loop_phase_ = false;
    send_goal(*goal, now_sec);
    step_count_ += 1;
}

void ExplorationLogic::handle_no_goal(double now_sec) {
    if (params_.enable_loop_closure) {
        if (!loop_phase_) {
            if (!no_frontier_since_) {
                no_frontier_since_ = now_sec;
                Action wait;
                wait.kind = ActionKind::Wait;
                wait.text = "frontiers";
                emit(wait);
                return;
            }
            const double idle = now_sec - *no_frontier_since_;
            // Strict less than the delay. Equality enters loop closure.
            if (idle < params_.loop_closure_trigger_delay) {
                Action wait;
                wait.kind = ActionKind::Wait;
                wait.text = "frontiers";
                emit(wait);
                return;
            }
            if (history_.empty()) {
                stop(now_sec);
                return;
            }
            loop_phase_ = true;
            loop_count_ = 0;
            loop_visited_now_.clear();
        }

        if (loop_count_ < params_.loop_closure_max_revisits) {
            const auto revisit = select_loop_closure();
            if (revisit) {
                send_goal(*revisit, now_sec);
                step_count_ += 1;
                loop_count_ += 1;
                return;
            }
        }
        loop_phase_ = false;
        stop(now_sec);
        return;
    }

    if (!stuck_since_) {
        stuck_since_ = now_sec;
        Action wait;
        wait.kind = ActionKind::Wait;
        wait.text = "stuck";
        emit(wait);
        return;
    }
    const double stuck_elapsed = now_sec - *stuck_since_;
    // Strict greater than 120 by default. Equality keeps waiting.
    // _stuck_retry_interval is never read by exploration_loop.
    if (stuck_elapsed > params_.max_stuck_duration) {
        stop(now_sec);
        return;
    }
    Action wait;
    wait.kind = ActionKind::Wait;
    wait.text = "stuck";
    emit(wait);
}

std::string ExplorationLogic::derived_state() const {
    if (!exploring_) return stored_state_;
    if (loop_phase_) return "LOOP_CLOSURE";
    if (params_.enable_region_filter && params_.region_shape_mode == "polygon" &&
        !map_.region_active) {
        return "WAITING_REGION";
    }
    if (has_goal_) return "NAVIGATING";
    if (post_reach_time_) return "UPDATING_MAP";
    if (no_frontier_since_) return "WAITING_FRONTIERS";
    if (stuck_since_) return "STUCK_RETRY";
    return "SELECTING_GOAL";
}

void ExplorationLogic::on_progress_timer(double now_sec) {
    if (!exploring_ && (stored_state_ == "COMPLETED" || stored_state_ == "STOPPED")) return;
    publish_progress(now_sec);
}

std::optional<double> ExplorationLogic::estimate_eta(double now_sec, double completion) {
    if (completion >= 1.0) {
        eta_seconds_ = 0.0;
        return 0.0;
    }
    if (!exploring_) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    if (!progress_samples_.empty() && now_sec < progress_samples_.back().first) {
        progress_samples_.clear();
    }
    progress_samples_.emplace_back(now_sec, completion);
    const double cutoff = now_sec - params_.progress_eta_window;
    while (progress_samples_.size() > 1 && progress_samples_.front().first < cutoff) {
        progress_samples_.pop_front();
    }
    if (progress_samples_.size() < 3) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    const double first_time = progress_samples_.front().first;
    const double duration = now_sec - first_time;
    const double net_gain = completion - progress_samples_.front().second;
    if (duration < 10.0 || net_gain < 0.001) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const auto& sample : progress_samples_) {
        mean_x += sample.first - first_time;
        mean_y += sample.second;
    }
    const double count = static_cast<double>(progress_samples_.size());
    mean_x /= count;
    mean_y /= count;
    double denominator = 0.0;
    double rate = 0.0;
    for (const auto& sample : progress_samples_) {
        const double x = (sample.first - first_time) - mean_x;
        const double y = sample.second - mean_y;
        denominator += x * x;
        rate += x * y;
    }
    if (denominator <= 0.0) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    rate /= denominator;
    if (rate <= 1e-6) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    const double estimate = (1.0 - completion) / rate;
    if (!std::isfinite(estimate) || estimate < 0.0 || estimate > 604800.0) {
        eta_seconds_.reset();
        return std::nullopt;
    }
    if (!eta_seconds_) eta_seconds_ = estimate;
    else eta_seconds_ = 0.7 * *eta_seconds_ + 0.3 * estimate;
    return eta_seconds_;
}

void ExplorationLogic::publish_progress(double now_sec) {
    if (!params_.progress_enabled) return;
    const double coverage = std::min(1.0, std::max(0.0, explored_ratio_));
    const double completion = std::min(1.0, coverage / params_.exploration_target_ratio);
    int filled = static_cast<int>(round_half_even(completion * params_.progress_bar_width));
    if (filled < 0) filled = 0;
    if (filled > params_.progress_bar_width) filled = params_.progress_bar_width;
    std::string bar(static_cast<std::size_t>(filled), '#');
    bar.append(static_cast<std::size_t>(params_.progress_bar_width - filled), '-');

    std::optional<double> elapsed;
    if (exploration_start_time_) {
        elapsed = std::max(0.0, now_sec - *exploration_start_time_);
    }
    const auto eta = estimate_eta(now_sec, completion);
    stored_state_ = derived_state();
    char buffer[640];
    std::snprintf(
        buffer, sizeof(buffer),
        "[ExploreProgress] [%s] %5.1f%% | coverage=%5.1f/%4.1f%% | "
        "state=%s | elapsed=%s | ETA=%s | step=%d/%d",
        bar.c_str(), completion * 100.0, coverage * 100.0,
        params_.exploration_target_ratio * 100.0, stored_state_.c_str(),
        format_duration(elapsed).c_str(), format_duration(eta).c_str(),
        step_count_, params_.max_steps);
    Action action;
    action.kind = ActionKind::PublishProgress;
    action.text = buffer;
    emit(action);
}

void ExplorationLogic::send_goal(frontier_core::GridPoint cell, double now_sec) {
    const auto world = frontier_core::cell_to_world(map_.info, cell.x, cell.y);
    goal_world_ = world;
    has_goal_ = true;
    last_grid_ = cell;
    has_last_grid_ = true;
    last_world_ = world;
    has_last_world_ = true;
    goal_sent_time_ = now_sec;
    plan_empty_count_ = 0;
    Action action;
    action.kind = ActionKind::PublishGoal;
    action.world = world;
    action.cell = cell;
    action.text = params_.map_frame;
    action.orientation_w = 1.0;
    emit(action);
}

void ExplorationLogic::add_history(frontier_core::WorldPoint world,
                                   frontier_core::GridPoint grid, double now_sec) {
    for (const auto& item : history_) {
        if (std::abs(item.gx - grid.x) <= 5 && std::abs(item.gy - grid.y) <= 5) return;
    }
    HistoryPoint point;
    point.wx = world.x;
    point.wy = world.y;
    point.gx = grid.x;
    point.gy = grid.y;
    point.time = now_sec;
    history_.push_back(point);
    if (history_.size() > static_cast<std::size_t>(200)) {
        history_.erase(history_.begin(), history_.end() - 200);
    }
}

std::optional<frontier_core::GridPoint> ExplorationLogic::select_frontier() {
    frontier_core::SelectInput input;
    input.method = params_.exploration_method;
    input.min_frontier_size = params_.min_frontier_size;
    input.local_radius = params_.local_radius;
    input.regional_explore = params_.regional_explore;
    input.max_frontier_resets = params_.max_frontier_resets;
    input.frontier_reset_count = reset_count_;
    input.snap_radius = params_.snap_radius;
    input.has_robot = has_pose_;
    input.robot = pose_;
    input.has_last_goal = has_last_grid_ && has_last_world_;
    input.last_goal_grid = last_grid_;
    input.last_goal_world = last_world_;
    input.visited = visited_;
    input.failed = failed_;
    const auto result = frontier_core::select_goal(map_, input);
    visited_ = result.visited;
    failed_ = result.failed;
    reset_count_ = result.frontier_reset_count;
    if (!result.has_goal) return std::nullopt;
    return result.goal;
}

std::optional<frontier_core::GridPoint> ExplorationLogic::select_loop_closure() {
    if (!has_pose_ || !has_map_ || map_.info.width <= 0 || map_.info.height <= 0) {
        return std::nullopt;
    }
    int rx = 0;
    int ry = 0;
    if (map_.info.resolution > 0.0) {
        rx = trunc_toward_zero((pose_.x - map_.info.origin_x) / map_.info.resolution);
        ry = trunc_toward_zero((pose_.y - map_.info.origin_y) / map_.info.resolution);
    }
    rx = std::max(0, std::min(map_.info.width - 1, rx));
    ry = std::max(0, std::min(map_.info.height - 1, ry));
    const double min_dist_sq =
        params_.loop_closure_min_distance * params_.loop_closure_min_distance;

    struct Candidate {
        int gx;
        int gy;
        double d2;
    };
    std::vector<Candidate> candidates;
    for (const auto& item : history_) {
        if (contains_point(loop_visited_now_, item.gx, item.gy)) continue;
        const double dx = static_cast<double>(item.gx - rx);
        const double dy = static_cast<double>(item.gy - ry);
        const double d2 = dx * dx + dy * dy;
        // Strict less than the minimum. Equality remains eligible.
        if (d2 < min_dist_sq) continue;
        if (item.gy >= 0 && item.gy < map_.info.height && item.gx >= 0 &&
            item.gx < map_.info.width) {
            const std::size_t index = static_cast<std::size_t>(
                item.gy * map_.info.width + item.gx);
            if (map_.obstacle[index] != 0) continue;
            if (map_.costmap_used && index < map_.costmap.size() &&
                map_.costmap[index] != 0) {
                continue;
            }
        }
        candidates.push_back(Candidate{item.gx, item.gy, d2});
    }
    if (candidates.empty()) return std::nullopt;
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Candidate& a, const Candidate& b) { return a.d2 > b.d2; });
    const auto snapped = frontier_core::snap_to_free_cell(
        candidates.front().gx, candidates.front().gy, map_, params_.snap_radius);
    insert_unique(loop_visited_now_, snapped.x, snapped.y);
    return snapped;
}

void ExplorationLogic::stop(double now_sec) {
    exploring_ = false;
    Action cancel;
    cancel.kind = ActionKind::CancelGoal;
    emit(cancel);
    has_goal_ = false;
    goal_sent_time_.reset();
    if (explored_ratio_ >= params_.exploration_target_ratio) stored_state_ = "COMPLETED";
    else stored_state_ = "STOPPED";
    publish_progress(now_sec);
    if (params_.save_data && has_map_) {
        Action save;
        save.kind = ActionKind::SaveMap;
        emit(save);
    }
    Action finish;
    finish.kind = ActionKind::Finish;
    finish.text = stored_state_;
    emit(finish);
}

void ExplorationLogic::shutdown() {
    if (exploring_ || has_goal_) {
        Action cancel;
        cancel.kind = ActionKind::CancelGoal;
        emit(cancel);
        has_goal_ = false;
        goal_sent_time_.reset();
    }
}

}  // namespace exploration_logic
