/*
NRMP explicit quadratic program for the differential-drive planner.

The formulation is derived from NavOA's NRMP module, which is licensed
under the GNU General Public License, version 3. This file is therefore
distributed under GPL-3.0-or-later. See <https://www.gnu.org/licenses/>.
*/
#ifndef NAVOA_NRMP_SOLVER_HPP
#define NAVOA_NRMP_SOLVER_HPP

#include <string>
#include <vector>

namespace navoa {
namespace nrmp {

/* Production diff-drive sizes used by the frozen baseline. */
constexpr int kStateDim = 3;
constexpr int kControlDim = 2;

/*
  Array layout is C order, matching the baseline npz files.

  nom_s, gamma_a: (3, horizon + 1), index i * (horizon + 1) + t
  gamma_b:        (horizon)
  A:              (horizon, 3, 3)
  B:              (horizon, 3, 2)
  C:              (horizon, 3) or (horizon, 3, 1)
  fa:             (horizon, max_obstacles, 2)
  fb:             (horizon, max_obstacles) or (horizon, max_obstacles, 1)
  speed_bound:    |u| limit, linear then angular
  acce_bound:     |du| limit per step, already multiplied by dt
*/
struct Input {
    int horizon = 5;
    int max_obstacles = 10;
    std::vector<double> nom_s;
    std::vector<double> gamma_a;
    std::vector<double> gamma_b;
    std::vector<double> A;
    std::vector<double> B;
    std::vector<double> C;
    std::vector<double> fa;
    std::vector<double> fb;
    double q_s = 0.35;
    double p_u = 2.5;
    double eta = 15.0;
    double d_min = 0.01;
    double d_max = 0.03;
    double bk = 0.1;
    double ro_obs = 400.0;
    double speed_bound[2] = {0.5, 0.8};
    double acce_bound[2] = {0.075, 0.12};
};

/*
  publish is the only permission to use v and w as a velocity command.
  On any rejection or solver failure, publish is false and v, w, state,
  control, and distance are empty of a usable command (v and w are 0).
*/
struct Result {
    bool publish = false;
    std::string status;
    int status_val = -1;
    int setup_code = -1;
    double v = 0.0;
    double w = 0.0;
    double objective = 0.0;
    int iterations = -1;
    std::vector<double> state;
    std::vector<double> control;
    std::vector<double> distance;
};

Result solve(const Input& input);

}  // namespace nrmp
}  // namespace navoa

#endif
