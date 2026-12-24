/*
NRMP explicit quadratic program for the differential-drive planner.

The formulation is derived from NavOA's NRMP module, which is licensed
under the GNU General Public License, version 3. This file is therefore
distributed under GPL-3.0-or-later. See <https://www.gnu.org/licenses/>.
*/
#include "nrmp_solver.hpp"

#include "osqp.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace navoa {
namespace nrmp {
namespace {

constexpr double kInfinity = 1.0e30;

bool finite_range(const double* data, int count) {
    for (int i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) return false;
    }
    return true;
}

bool finite_vector(const std::vector<double>& values) {
    return finite_range(values.data(), static_cast<int>(values.size()));
}

Result reject(const std::string& status) {
    Result result;
    result.publish = false;
    result.status = status;
    result.v = 0.0;
    result.w = 0.0;
    return result;
}

bool shape_ok(const Input& in) {
    if (in.horizon <= 0 || in.max_obstacles < 0) return false;
    const int steps = in.horizon;
    const int states = steps + 1;
    const int obstacles = in.max_obstacles;
    if (static_cast<int>(in.nom_s.size()) != kStateDim * states) return false;
    if (static_cast<int>(in.gamma_a.size()) != kStateDim * states) return false;
    if (static_cast<int>(in.gamma_b.size()) != steps) return false;
    if (static_cast<int>(in.A.size()) != steps * kStateDim * kStateDim) return false;
    if (static_cast<int>(in.B.size()) != steps * kStateDim * kControlDim) return false;
    if (static_cast<int>(in.C.size()) != steps * kStateDim) return false;
    if (static_cast<int>(in.fa.size()) != steps * obstacles * kControlDim) return false;
    if (static_cast<int>(in.fb.size()) != steps * obstacles) return false;
    return true;
}

bool values_finite(const Input& in) {
    if (!finite_vector(in.nom_s) || !finite_vector(in.gamma_a) || !finite_vector(in.gamma_b)) return false;
    if (!finite_vector(in.A) || !finite_vector(in.B) || !finite_vector(in.C)) return false;
    if (!finite_vector(in.fa) || !finite_vector(in.fb)) return false;
    const double scalars[] = {in.q_s, in.p_u, in.eta, in.d_min, in.d_max, in.bk, in.ro_obs,
                              in.speed_bound[0], in.speed_bound[1], in.acce_bound[0], in.acce_bound[1]};
    return finite_range(scalars, 11);
}

struct Matrix {
    int rows = 0;
    int cols = 0;
    std::vector<OSQPInt> column_pointer;
    std::vector<OSQPInt> row_index;
    std::vector<OSQPFloat> value;
    OSQPCscMatrix csc{};

    void bind() {
        csc.m = rows;
        csc.n = cols;
        csc.p = column_pointer.data();
        csc.i = row_index.data();
        csc.x = value.data();
        csc.nzmax = static_cast<OSQPInt>(value.size());
        csc.nz = -1;
        csc.owned = 0;
    }
};

Matrix diagonal_matrix(const std::vector<double>& diagonal) {
    Matrix matrix;
    matrix.rows = matrix.cols = static_cast<int>(diagonal.size());
    matrix.column_pointer.resize(diagonal.size() + 1);
    matrix.row_index.resize(diagonal.size());
    matrix.value.resize(diagonal.size());
    for (size_t column = 0; column < diagonal.size(); ++column) {
        matrix.column_pointer[column] = static_cast<OSQPInt>(column);
        matrix.row_index[column] = static_cast<OSQPInt>(column);
        matrix.value[column] = diagonal[column];
    }
    matrix.column_pointer.back() = static_cast<OSQPInt>(diagonal.size());
    matrix.bind();
    return matrix;
}

struct Triplet {
    int row;
    int column;
    double value;
};

Matrix compress(int rows, int cols, const std::vector<Triplet>& triplets) {
    std::vector<std::vector<std::pair<int, double>>> columns(cols);
    for (const Triplet& triplet : triplets) {
        if (triplet.value == 0.0) continue;
        columns[triplet.column].push_back({triplet.row, triplet.value});
    }
    Matrix matrix;
    matrix.rows = rows;
    matrix.cols = cols;
    matrix.column_pointer.assign(cols + 1, 0);
    for (int column = 0; column < cols; ++column) {
        auto& entries = columns[column];
        std::sort(entries.begin(), entries.end());
        std::vector<std::pair<int, double>> merged;
        for (const auto& entry : entries) {
            if (!merged.empty() && merged.back().first == entry.first) merged.back().second += entry.second;
            else merged.push_back(entry);
        }
        matrix.column_pointer[column + 1] = matrix.column_pointer[column] + static_cast<OSQPInt>(merged.size());
        for (const auto& entry : merged) {
            matrix.row_index.push_back(entry.first);
            matrix.value.push_back(entry.second);
        }
    }
    matrix.bind();
    return matrix;
}

double state_at(const Input& in, const std::vector<double>& values, int t, int i) {
    return values[i * (in.horizon + 1) + t];
}

double matrix_at(const std::vector<double>& values, int t, int i, int j, int inner) {
    return values[(t * kStateDim + i) * inner + j];
}

}  // namespace

Result solve(const Input& input) {
    if (!shape_ok(input)) return reject("rejected_bad_shape");
    if (!values_finite(input)) return reject("rejected_non_finite_input");

    const int steps = input.horizon;
    const int obstacles = input.max_obstacles;
    const int state_count = kStateDim * (steps + 1);
    const int control_count = kControlDim * steps;
    const int distance_count = steps;
    const int slack_count = steps * obstacles;
    const int variable_count = state_count + control_count + distance_count + slack_count;
    const int control_offset = state_count;
    const int distance_offset = control_offset + control_count;
    const int slack_offset = distance_offset + distance_count;

    std::vector<double> diagonal(variable_count, 0.0);
    std::vector<double> linear(variable_count, 0.0);
    for (int t = 0; t < steps + 1; ++t) {
        for (int i = 0; i < kStateDim; ++i) {
            const int index = t * kStateDim + i;
            diagonal[index] = 2.0 * input.q_s * input.q_s + input.bk;
            linear[index] = -2.0 * input.q_s * state_at(input, input.gamma_a, t, i) -
                            input.bk * state_at(input, input.nom_s, t, i);
        }
    }
    for (int t = 0; t < steps; ++t) {
        const int linear_speed = control_offset + t * kControlDim;
        diagonal[linear_speed] = 2.0 * input.p_u * input.p_u;
        linear[linear_speed] = -2.0 * input.p_u * input.gamma_b[t];
        linear[distance_offset + t] = -input.eta;
    }
    for (int k = 0; k < slack_count; ++k) diagonal[slack_offset + k] = input.ro_obs;

    std::vector<double> lower;
    std::vector<double> upper;
    std::vector<Triplet> triplets;
    auto add_row = [&](const std::vector<std::pair<int, double>>& terms, double lo, double hi) {
        const int row = static_cast<int>(lower.size());
        for (const auto& term : terms) triplets.push_back({row, term.first, term.second});
        lower.push_back(lo);
        upper.push_back(hi);
    };

    for (int i = 0; i < kStateDim; ++i) {
        const double value = state_at(input, input.nom_s, 0, i);
        add_row({{i, 1.0}}, value, value);
    }
    for (int t = 0; t < steps; ++t) {
        for (int i = 0; i < kStateDim; ++i) {
            std::vector<std::pair<int, double>> terms = {{(t + 1) * kStateDim + i, 1.0}};
            for (int j = 0; j < kStateDim; ++j) {
                terms.push_back({t * kStateDim + j, -matrix_at(input.A, t, i, j, kStateDim)});
            }
            for (int j = 0; j < kControlDim; ++j) {
                terms.push_back({control_offset + t * kControlDim + j, -matrix_at(input.B, t, i, j, kControlDim)});
            }
            const double affine = input.C[t * kStateDim + i];
            add_row(terms, affine, affine);
        }
    }
    for (int t = 0; t < steps; ++t) {
        for (int i = 0; i < kControlDim; ++i) {
            add_row({{control_offset + t * kControlDim + i, 1.0}}, -input.speed_bound[i], input.speed_bound[i]);
        }
    }
    for (int t = 0; t < steps - 1; ++t) {
        for (int i = 0; i < kControlDim; ++i) {
            add_row({{control_offset + (t + 1) * kControlDim + i, 1.0},
                     {control_offset + t * kControlDim + i, -1.0}},
                    -input.acce_bound[i], input.acce_bound[i]);
        }
    }
    for (int t = 0; t < steps; ++t) add_row({{distance_offset + t, 1.0}}, input.d_min, input.d_max);
    for (int k = 0; k < slack_count; ++k) add_row({{slack_offset + k, 1.0}}, 0.0, kInfinity);
    for (int t = 0; t < steps; ++t) {
        for (int k = 0; k < obstacles; ++k) {
            const int obstacle = t * obstacles + k;
            add_row({{(t + 1) * kStateDim + 0, input.fa[obstacle * 2]},
                     {(t + 1) * kStateDim + 1, input.fa[obstacle * 2 + 1]},
                     {distance_offset + t, -1.0},
                     {slack_offset + obstacle, 1.0}},
                    input.fb[obstacle], kInfinity);
        }
    }

    if (!finite_vector(linear) || !finite_vector(lower) || !finite_vector(upper) || !finite_vector(diagonal)) {
        return reject("rejected_non_finite_input");
    }

    Matrix cost = diagonal_matrix(diagonal);
    Matrix constraints = compress(static_cast<int>(lower.size()), variable_count, triplets);
    cost.bind();
    constraints.bind();

    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.polishing = 1;
    settings.eps_abs = 1.0e-5;
    settings.eps_rel = 1.0e-5;
    settings.max_iter = 10000;

    OSQPSolver* solver = nullptr;
    const OSQPInt setup_code = osqp_setup(&solver, &cost.csc, linear.data(), &constraints.csc, lower.data(),
                                          upper.data(), constraints.rows, constraints.cols, &settings);
    Result result;
    result.setup_code = static_cast<int>(setup_code);
    if (setup_code != 0 || solver == nullptr) {
        result.publish = false;
        result.status = "setup_failed";
        result.v = 0.0;
        result.w = 0.0;
        return result;
    }

    const OSQPInt solve_code = osqp_solve(solver);
    result.status_val = static_cast<int>(solver->info->status_val);
    result.status = solver->info->status;
    result.objective = solver->info->obj_val;
    result.iterations = static_cast<int>(solver->info->iter);
    std::vector<double> solution;
    if (solver->solution != nullptr && solver->solution->x != nullptr) {
        solution.assign(solver->solution->x, solver->solution->x + variable_count);
    }
    osqp_cleanup(solver);

    const bool finite_solution = solution.size() == static_cast<size_t>(variable_count) && finite_vector(solution);
    result.publish = solve_code == 0 && result.status_val == OSQP_SOLVED && finite_solution;
    if (!result.publish) {
        result.v = 0.0;
        result.w = 0.0;
        result.state.clear();
        result.control.clear();
        result.distance.clear();
        return result;
    }

    result.state.assign(kStateDim * (steps + 1), 0.0);
    result.control.assign(kControlDim * steps, 0.0);
    result.distance.assign(steps, 0.0);
    for (int t = 0; t < steps + 1; ++t) {
        for (int i = 0; i < kStateDim; ++i) result.state[i * (steps + 1) + t] = solution[t * kStateDim + i];
    }
    for (int t = 0; t < steps; ++t) {
        for (int i = 0; i < kControlDim; ++i) {
            result.control[i * steps + t] = solution[control_offset + t * kControlDim + i];
        }
        result.distance[t] = solution[distance_offset + t];
    }
    result.v = result.control[0];
    result.w = result.control[steps];
    return result;
}

}  // namespace nrmp
}  // namespace navoa
