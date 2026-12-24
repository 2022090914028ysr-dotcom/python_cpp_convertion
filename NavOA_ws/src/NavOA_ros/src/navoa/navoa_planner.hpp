/*
NavOA.forward and InitialPath for the differential-drive planner.

The path sampler, tracking index, arrival test, and nominal integration follow
NavOA.py and initial_path.py. Those sources are GPL-3.0-or-later, so this
file is too.
*/
#ifndef NAVOA_PLANNER_HPP
#define NAVOA_PLANNER_HPP

#include "pan_solver.hpp"

#include <array>
#include <string>
#include <vector>

namespace navoa {
namespace planner {

struct Config {
    int horizon = 5;
    double dt = 0.3;
    double ref_speed = 0.5; /* Launch overrides the YAML value 1.5. */
    double interval = 0.09;
    double arrive_threshold = 0.3;
    double close_threshold = 0.1;
    int arrive_index_threshold = 3;
    int ind_range = 30;
    double max_tracking_distance = 1.0;
    bool loop = false;
    double collision_threshold = -1.0;
    pan::Config pan;
};

struct Point {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    double gear = 1.0;
};

/*
  command_valid is the only permission to use v and w.
  Arrival and collision stops are valid zero commands. Solver failure and a
  non-finite PAN input leave command_valid false and do not replace cur_vel.
*/
struct Result {
    bool command_valid = false;
    bool arrive = false;
    bool stop = false;
    double v = 0.0;
    double w = 0.0;
    std::string status;
    int point_index = 0;
    int curve_index = 0;
    int last_valid_index = 0;
    int pan_rounds = 0;
    bool pan_memory = false;
    float min_distance = 0.f;
    bool nominal_ready = false;
    std::vector<float> nom_s;
    std::vector<float> nom_u;
    std::vector<float> ref_s;
    std::vector<float> ref_us;
    /* Last round of this forward only. Empty on arrival and on solver failure. */
    bool plan_ready = false;
    std::vector<float> opt_s;
    bool obstacles_present = false;
    std::vector<float> dune_xy;
    std::vector<float> nrmp_xy;
};

class Planner {
public:
    explicit Planner(Config config);
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;

    bool model_ready() const;
    const std::string& model_status() const;

    void set_reference_speed(double speed);
    void set_distance_bounds(float d_min, float d_max);
    void update_initial_path_from_goal(const double start[3], const double goal[3]);
    void update_initial_path_from_waypoints(const std::vector<std::array<double, 3>>& waypoints);
    void set_initial_path(const std::vector<Point>& path);
    /* Clears path indices, cur_vel, and arrive/stop. PAN stop memory and min_distance stay. */
    void reset();

    Result forward(const double state[3], const pan::Obstacle& obstacle);

    std::vector<double> path_points() const;
    std::vector<float> cur_vel() const;
    int point_index() const;
    int curve_index() const;
    int last_valid_index() const;
    bool arrive_flag() const;
    bool stop_flag() const;
    double interval() const;
    float min_distance() const;
    bool pan_memory_present() const;
    std::vector<float> pan_memory_nom_s() const;
    std::vector<float> pan_memory_nom_u() const;

private:
    Config config_;
    pan::Planner pan_;
    std::vector<std::vector<Point>> curves_;
    int curve_index_ = 0;
    int point_index_ = 0;
    int last_valid_index_ = 0;
    std::vector<float> cur_vel_;
    bool arrive_ = false;
    bool stop_ = false;

    void split_and_reset(const std::vector<Point>& path);
    std::vector<Point>& current_curve();
    const std::vector<Point>& current_curve() const;
    bool check_arrive(const double state[3]);
    void build_nominal(const double state[3], std::vector<float>& nom_s, std::vector<float>& nom_u,
                       std::vector<float>& ref_s, std::vector<float>& ref_us);
};

}  // namespace planner
}  // namespace navoa

#endif
