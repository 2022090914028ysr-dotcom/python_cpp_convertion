/*
Planner configuration in the production override order. GPL-3.0-or-later.

The order matches NavOA_core.py:
  1. ~config_file YAML is required.
  2. The ROS pan dictionary replaces the YAML pan section.
  3. ~ref_speed, when present, overrides the YAML speed.
  4. dynamic_reconfigure then starts from its cfg default 0.1, copies ~ref_speed
     when that parameter exists, clamps to [0, 5], and that value is final.
*/
#ifndef NAVOA_CONFIG_HPP
#define NAVOA_CONFIG_HPP

#include <string>
#include <vector>

namespace navoa {
namespace config {

constexpr double kRefSpeedDefault = 0.1;
constexpr double kRefSpeedMin = 0.0;
constexpr double kRefSpeedMax = 5.0;

struct Overlay {
    std::string config_file;
    bool has_ref_speed = false;
    double ref_speed = 0.0;
    bool use_rknn = false;
    std::string dune_rknn;
    std::string dune_checkpoint;
    std::string rknn_target;
    std::string rknn_core = "auto";
};

struct PlanConfig {
    int horizon = 5;
    double dt = 0.3;
    double ref_speed = kRefSpeedDefault;
    double collision_threshold = -1.0;
    double interval = 0.09;
    double arrive_threshold = 0.3;
    double close_threshold = 0.1;
    int arrive_index_threshold = 3;
    int ind_range = 30;
    double max_tracking_distance = 1.0;
    bool loop = false;
    double max_speed[2] = {0.5, 0.8};
    double max_acce[2] = {0.25, 0.4};
    double acce_bound[2] = {0.075, 0.12};
    double length = 0.55;
    double width = 0.45;
    int iter_num = 2;
    int dune_max_num = 100;
    int nrmp_max_num = 10;
    double iter_threshold = 0.1;
    double q_s = 0.35;
    double p_u = 2.5;
    double eta = 15.0;
    double d_min = 0.01;
    double d_max = 0.03;
    double bk = 0.1;
    double ro_obs = 400.0;
    std::vector<float> G;
    std::vector<float> h;
    std::string model_path;
    std::string curve_style = "line";
    std::string kinematics = "diff";
};

struct ResolveResult {
    bool ok = false;
    std::string error;
    PlanConfig plan;
};

ResolveResult resolve_yaml(const std::string& yaml_text, const Overlay& overlay);
ResolveResult resolve_config_file(const Overlay& overlay);

}  // namespace config
}  // namespace navoa

#endif
