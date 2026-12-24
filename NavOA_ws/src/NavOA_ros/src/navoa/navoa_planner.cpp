/*
NavOA.forward and the line InitialPath used by the differential-drive robot.

Path sampling, the tracking window, arrival, and the nominal rollout follow
NavOA.py and initial_path.py. Those sources are GPL-3.0-or-later, so this
file is too.
*/
#include "navoa_planner.hpp"
#include "../navoa_ros/navoa_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace navoa {
namespace planner {
namespace {

constexpr double kPi = 3.14159265358979323846;

double WrapToPi(double rad) {
    while (rad > kPi) rad -= 2.0 * kPi;
    while (rad < -kPi) rad += 2.0 * kPi;
    return rad;
}

double hypot_sq(double dx, double dy) { return std::sqrt(dx * dx + dy * dy); }

struct Pose {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

Pose integrate_diff(Pose state, double v, double w, double dt) {
    Pose next;
    next.x = state.x + dt * v * std::cos(state.theta);
    next.y = state.y + dt * v * std::sin(state.theta);
    next.theta = state.theta + dt * w;
    return next;
}

struct RefCol {
    bool bound = false;
    int index = -1;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

void write_bound_yaw(std::vector<Point>& curve, std::vector<RefCol>& cols, int index, double theta) {
    curve[static_cast<size_t>(index)].theta = theta;
    for (RefCol& col : cols) {
        if (col.bound && col.index == index) col.theta = theta;
    }
}

bool circle_segment(double cx, double cy, double radius, double sx, double sy, double ex, double ey,
                    double& hit_x, double& hit_y) {
    const double dx = ex - sx;
    const double dy = ey - sy;
    if (std::sqrt(dx * dx + dy * dy) == 0.0) return false;
    const double fx = sx - cx;
    const double fy = sy - cy;
    const double a = dx * dx + dy * dy;
    const double b = 2.0 * (fx * dx + fy * dy);
    const double c = fx * fx + fy * fy - radius * radius;
    const double discriminant = b * b - 4.0 * a * c;
    if (discriminant < 0.0) return false;
    const double t2 = (-b + std::sqrt(discriminant)) / (2.0 * a);
    if (t2 >= 0.0 && t2 <= 1.0) {
        hit_x = sx + t2 * dx;
        hit_y = sy + t2 * dy;
        return true;
    }
    return false;
}

struct Hit {
    bool bound = false;
    int index = -1;
    int ref_index = 0;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

Hit find_interaction(std::vector<Point>& curve, std::vector<RefCol>& cols, double cx, double cy,
                     int ref_index, double length) {
    const int last = static_cast<int>(curve.size()) - 1;
    while (true) {
        if (ref_index > last - 1) {
            const double wrapped = WrapToPi(curve[static_cast<size_t>(last)].theta);
            write_bound_yaw(curve, cols, last, wrapped);
            Hit hit;
            hit.bound = true;
            hit.index = last;
            hit.ref_index = ref_index;
            hit.x = curve[static_cast<size_t>(last)].x;
            hit.y = curve[static_cast<size_t>(last)].y;
            hit.theta = curve[static_cast<size_t>(last)].theta;
            return hit;
        }
        const Point& current = curve[static_cast<size_t>(ref_index)];
        const Point& next = curve[static_cast<size_t>(ref_index + 1)];
        double hit_x = 0.0;
        double hit_y = 0.0;
        if (circle_segment(cx, cy, length, current.x, current.y, next.x, next.y, hit_x, hit_y)) {
            const double diff = WrapToPi(next.theta - current.theta);
            Hit hit;
            hit.bound = false;
            hit.index = -1;
            hit.ref_index = ref_index;
            hit.x = hit_x;
            hit.y = hit_y;
            hit.theta = WrapToPi(current.theta + diff / 2.0);
            return hit;
        }
        ++ref_index;
    }
}

double average_interval(const std::vector<Point>& path) {
    if (path.size() < 2) return 0.0;
    double sum = 0.0;
    for (size_t i = 1; i < path.size(); ++i) {
        sum += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    }
    return sum / static_cast<double>(path.size() - 1);
}

std::vector<Point> generate_line(const Point& start, const Point& end, double step) {
    std::vector<Point> single;
    single.push_back(start);
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length = std::sqrt(dx * dx + dy * dy);
    const double theta = std::atan2(dy, dx);
    const double dir_x = length == 0.0 ? 0.0 : dx / length;
    const double dir_y = length == 0.0 ? 0.0 : dy / length;
    double covered = 0.0;
    while ((covered + step) < length) {
        covered += step;
        Point point;
        point.x = start.x + covered * dir_x;
        point.y = start.y + covered * dir_y;
        point.theta = theta;
        point.gear = 1.0;
        single.push_back(point);
    }
    Point finish = end;
    finish.gear = 1.0;
    single.push_back(finish);
    return single;
}

std::vector<Point> line_from_waypoints(const std::vector<Point>& waypoints, double step) {
    std::vector<Point> curve;
    Point first = waypoints.front();
    first.gear = 1.0;
    curve.push_back(first);
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const std::vector<Point> single = generate_line(waypoints[i], waypoints[i + 1], step);
        curve.insert(curve.end(), single.begin() + 1, single.end());
    }
    return curve;
}

bool finite_vector(const std::vector<float>& values) {
    for (float value : values) {
        if (!std::isfinite(value)) return false;
    }
    return true;
}

std::vector<float> pack_states(const std::vector<Pose>& states) {
    const int cols = static_cast<int>(states.size());
    std::vector<float> packed(static_cast<size_t>(3 * cols));
    for (int col = 0; col < cols; ++col) {
        packed[static_cast<size_t>(col)] = static_cast<float>(states[static_cast<size_t>(col)].x);
        packed[static_cast<size_t>(cols + col)] = static_cast<float>(states[static_cast<size_t>(col)].y);
        packed[static_cast<size_t>(2 * cols + col)] = static_cast<float>(states[static_cast<size_t>(col)].theta);
    }
    return packed;
}

std::vector<float> pack_refs(const std::vector<RefCol>& cols) {
    const int count = static_cast<int>(cols.size());
    std::vector<float> packed(static_cast<size_t>(3 * count));
    for (int col = 0; col < count; ++col) {
        packed[static_cast<size_t>(col)] = static_cast<float>(cols[static_cast<size_t>(col)].x);
        packed[static_cast<size_t>(count + col)] = static_cast<float>(cols[static_cast<size_t>(col)].y);
        packed[static_cast<size_t>(2 * count + col)] = static_cast<float>(cols[static_cast<size_t>(col)].theta);
    }
    return packed;
}

}  // namespace

Planner::Planner(Config config) : config_(std::move(config)), pan_(config_.pan) {
    cur_vel_.assign(static_cast<size_t>(std::max(config_.horizon, 0) * 2), 0.f);
}

bool Planner::model_ready() const { return pan_.model_ready(); }

const std::string& Planner::model_status() const { return pan_.model_status(); }

void Planner::set_reference_speed(double speed) { config_.ref_speed = speed; }

void Planner::set_distance_bounds(float d_min, float d_max) { pan_.set_distance_bounds(d_min, d_max); }

void Planner::split_and_reset(const std::vector<Point>& path) {
    curves_.clear();
    if (!path.empty()) {
        std::vector<Point> current;
        double gear = path.front().gear;
        for (const Point& point : path) {
            if (point.gear != gear) {
                curves_.push_back(std::move(current));
                current.clear();
                gear = point.gear;
            }
            current.push_back(point);
        }
        if (!current.empty()) curves_.push_back(std::move(current));
    }
    curve_index_ = 0;
    point_index_ = 0;
    last_valid_index_ = 0;
}

void Planner::update_initial_path_from_goal(const double start[3], const double goal[3]) {
    std::vector<Point> waypoints(2);
    waypoints[0] = Point{start[0], start[1], start[2], 1.0};
    waypoints[1] = Point{goal[0], goal[1], goal[2], 1.0};
    if (config_.loop) waypoints.push_back(waypoints.front());
    split_and_reset(line_from_waypoints(waypoints, config_.interval));
}

void Planner::update_initial_path_from_waypoints(const std::vector<std::array<double, 3>>& waypoints) {
    std::vector<Point> points;
    points.reserve(waypoints.size());
    for (const std::array<double, 3>& waypoint : waypoints) {
        points.push_back(Point{waypoint[0], waypoint[1], waypoint[2], 1.0});
    }
    split_and_reset(points.empty() ? points : line_from_waypoints(points, config_.interval));
}

void Planner::set_initial_path(const std::vector<Point>& path) {
    config_.interval = average_interval(path);
    split_and_reset(path);
}

void Planner::reset() {
    point_index_ = 0;
    curve_index_ = 0;
    last_valid_index_ = 0;
    stop_ = false;
    arrive_ = false;
    std::fill(cur_vel_.begin(), cur_vel_.end(), 0.f);
}

std::vector<Point>& Planner::current_curve() { return curves_.at(static_cast<size_t>(curve_index_)); }

const std::vector<Point>& Planner::current_curve() const {
    return curves_.at(static_cast<size_t>(curve_index_));
}

bool Planner::check_arrive(const double state[3]) {
    const std::vector<Point>& curve = current_curve();
    double min_dis = std::numeric_limits<double>::infinity();
    int best = point_index_;
    const int start = std::max(point_index_ - config_.ind_range, 0);
    const int end = std::min(point_index_ + config_.ind_range, static_cast<int>(curve.size()));
    for (int index = start; index < end; ++index) {
        const Point& point = curve[static_cast<size_t>(index)];
        const double dis = hypot_sq(state[0] - point.x, state[1] - point.y);
        if (dis < min_dis) {
            min_dis = dis;
            best = index;
            if (dis < config_.close_threshold) break;
        }
    }
    if (min_dis <= config_.max_tracking_distance) {
        point_index_ = best;
        last_valid_index_ = best;
    } else {
        point_index_ = last_valid_index_;
    }

    const Point& final_point = curve.back();
    const double arrive_distance = hypot_sq(state[0] - final_point.x, state[1] - final_point.y);
    const bool reached = arrive_distance < config_.arrive_threshold &&
                         point_index_ >= static_cast<int>(curve.size()) - config_.arrive_index_threshold;
    if (!reached) return false;
    ++curve_index_;
    point_index_ = 0;
    if (curve_index_ >= static_cast<int>(curves_.size())) {
        curve_index_ = 0;
        point_index_ = 0;
        return !config_.loop;
    }
    return false;
}

void Planner::build_nominal(const double state[3], std::vector<float>& nom_s, std::vector<float>& nom_u,
                            std::vector<float>& ref_s, std::vector<float>& ref_us) {
    std::vector<Point>& curve = current_curve();
    const int horizon = config_.horizon;
    const Point& current = curve.at(static_cast<size_t>(point_index_));
    std::vector<RefCol> refs;
    refs.push_back(RefCol{false, -1, current.x, current.y, current.theta});
    std::vector<Pose> predicted;
    predicted.push_back(Pose{state[0], state[1], state[2]});
    std::vector<double> gears(static_cast<size_t>(horizon), current.gear);
    int ref_index = point_index_;
    double ref_x = current.x;
    double ref_y = current.y;
    const double travel = config_.ref_speed * config_.dt;

    for (int step = 0; step < horizon; ++step) {
        const double v = static_cast<double>(cur_vel_[static_cast<size_t>(step)]);
        const double w = static_cast<double>(cur_vel_[static_cast<size_t>(horizon + step)]);
        predicted.push_back(integrate_diff(predicted.back(), v, w, config_.dt));
        bool bound = false;
        int bound_index = -1;
        double ref_theta = 0.0;
        if (travel >= config_.interval) {
            ref_index += static_cast<int>(travel / config_.interval);
            if (ref_index > static_cast<int>(curve.size()) - 1) {
                ref_index = static_cast<int>(curve.size()) - 1;
                gears[static_cast<size_t>(step)] = 0.0;
            }
            const Point& sampled = curve[static_cast<size_t>(ref_index)];
            ref_x = sampled.x;
            ref_y = sampled.y;
            ref_theta = sampled.theta;
            bound = true;
            bound_index = ref_index;
        } else {
            const Hit hit = find_interaction(curve, refs, ref_x, ref_y, ref_index, travel);
            ref_index = hit.ref_index;
            ref_x = hit.x;
            ref_y = hit.y;
            ref_theta = hit.theta;
            bound = hit.bound;
            bound_index = hit.index;
            if (ref_index > static_cast<int>(curve.size()) - 1) gears[static_cast<size_t>(step)] = 0.0;
        }
        const double new_yaw = predicted.back().theta + WrapToPi(ref_theta - predicted.back().theta);
        if (bound) write_bound_yaw(curve, refs, bound_index, new_yaw);
        refs.push_back(RefCol{bound, bound_index, ref_x, ref_y, new_yaw});
    }

    nom_s = pack_states(predicted);
    nom_u = cur_vel_;
    ref_s = pack_refs(refs);
    ref_us.resize(static_cast<size_t>(horizon));
    for (int step = 0; step < horizon; ++step) {
        ref_us[static_cast<size_t>(step)] =
            static_cast<float>(gears[static_cast<size_t>(step)] * config_.ref_speed);
    }
}

Result Planner::forward(const double state[3], const pan::Obstacle& obstacle) {
    Result out;
    out.arrive = arrive_;
    out.stop = stop_;
    out.min_distance = pan_.min_distance();
    out.pan_memory = pan_.memory_present();
    if (curves_.empty()) {
        out.command_valid = false;
        out.status = "no_path";
        return out;
    }
    if (check_arrive(state)) {
        arrive_ = true;
        out.arrive = true;
        out.stop = stop_;
        out.command_valid = true;
        out.v = 0.0;
        out.w = 0.0;
        out.status = "arrive";
        out.point_index = point_index_;
        out.curve_index = curve_index_;
        out.last_valid_index = last_valid_index_;
        out.min_distance = pan_.min_distance();
        out.pan_memory = pan_.memory_present();
        return out;
    }

    build_nominal(state, out.nom_s, out.nom_u, out.ref_s, out.ref_us);
    out.nominal_ready = true;
    out.point_index = point_index_;
    out.curve_index = curve_index_;
    out.last_valid_index = last_valid_index_;
    const bool input_finite = std::isfinite(state[0]) && std::isfinite(state[1]) && std::isfinite(state[2]) &&
                              finite_vector(out.nom_s) && finite_vector(out.nom_u) && finite_vector(out.ref_s) &&
                              finite_vector(out.ref_us);
    if (!input_finite) {
        out.command_valid = false;
        out.v = 0.0;
        out.w = 0.0;
        out.status = "rejected_non_finite_input";
        out.min_distance = pan_.min_distance();
        out.pan_memory = pan_.memory_present();
        return out;
    }
    pan::Nominal nominal;
    nominal.nom_s = out.nom_s;
    nominal.nom_u = out.nom_u;
    nominal.ref_s = out.ref_s;
    nominal.ref_us = out.ref_us;
    const pan::ForwardResult solved = pan_.forward(nominal, obstacle);
    out.pan_rounds = solved.executed_rounds;
    out.pan_memory = pan_.memory_present();
    out.min_distance = pan_.min_distance();
    out.point_index = point_index_;
    out.curve_index = curve_index_;
    out.last_valid_index = last_valid_index_;
    out.arrive = arrive_;

    const bool solved_finite = solved.publish && std::isfinite(solved.v) && std::isfinite(solved.w);
    if (!input_finite || !solved_finite) {
        out.command_valid = false;
        out.v = 0.0;
        out.w = 0.0;
        out.status = !input_finite ? "rejected_non_finite_input" : solved.status;
        return out;
    }

    if (solved.rounds.empty() || solved.rounds.back().output_nom_u.size() != cur_vel_.size()) {
        out.command_valid = false;
        out.v = 0.0;
        out.w = 0.0;
        out.status = "bad_solution_shape";
        return out;
    }
    const pan::RoundRecord& last = solved.rounds.back();
    const int frames = config_.horizon + 1;
    const int state_count = 3 * frames;
    if (static_cast<int>(last.output_nom_s.size()) == state_count) {
        out.opt_s = last.output_nom_s;
        out.plan_ready = true;
    }
    if (last.dune_called && last.point_count > 0) {
        const int keep = std::min(last.point_count, config_.pan.nrmp_max_num);
        std::vector<float> dune_xy;
        std::vector<float> nrmp_xy;
        if (navoa::core::copy_frame0_xy(last.obstacle_points, frames, last.point_count, last.point_count, dune_xy) &&
            navoa::core::copy_frame0_xy(last.sorted_points, frames, last.point_count, keep, nrmp_xy)) {
            out.obstacles_present = true;
            out.dune_xy = std::move(dune_xy);
            out.nrmp_xy = std::move(nrmp_xy);
        }
    }
    cur_vel_ = last.output_nom_u;
    const double closest = static_cast<double>(pan_.min_distance());
    if (stop_) {
        /* Latched: stay stopped until the obstacle clears by a margin. This
           removes the stop<->command oscillation when the robot sits right at the
           threshold, which was making the two-legged walk jerky. */
        if (closest > config_.collision_threshold + 0.06) {
            stop_ = false;
        } else {
            out.stop = true;
            out.command_valid = true;
            out.v = 0.0;
            out.w = 0.0;
            out.status = "stop";
            return out;
        }
    } else if (closest < config_.collision_threshold) {
        stop_ = true;
        out.stop = true;
        out.command_valid = true;
        out.v = 0.0;
        out.w = 0.0;
        out.status = "stop";
        return out;
    }
    stop_ = false;
    out.stop = false;
    out.command_valid = true;
    out.v = solved.v;
    out.w = solved.w;
    out.status = "solved";
    return out;
}

std::vector<double> Planner::path_points() const {
    std::vector<double> values;
    for (const std::vector<Point>& curve : curves_) {
        for (const Point& point : curve) {
            values.push_back(point.x);
            values.push_back(point.y);
            values.push_back(point.theta);
            values.push_back(point.gear);
        }
    }
    return values;
}

std::vector<float> Planner::cur_vel() const { return cur_vel_; }

int Planner::point_index() const { return point_index_; }

int Planner::curve_index() const { return curve_index_; }

int Planner::last_valid_index() const { return last_valid_index_; }

bool Planner::arrive_flag() const { return arrive_; }

bool Planner::stop_flag() const { return stop_; }

double Planner::interval() const { return config_.interval; }

float Planner::min_distance() const { return pan_.min_distance(); }

bool Planner::pan_memory_present() const { return pan_.memory_present(); }

std::vector<float> Planner::pan_memory_nom_s() const { return pan_.memory_nom_s(); }

std::vector<float> Planner::pan_memory_nom_u() const { return pan_.memory_nom_u(); }

}  // namespace planner
}  // namespace navoa
