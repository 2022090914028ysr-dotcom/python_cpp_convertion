/*
PAN iteration, differential-drive linearization, and fa/fb assembly.

A, B, and C are the matrices robot.linear_diff_model builds while
NRMP.forward is running inside PAN.forward. pan.py does not contain
the formula itself. Time index t uses nom_s[:, t] and nom_u[:, t].
phi is the yaw, v is the linear speed, and dt is the float32 step.

GPL-3.0-or-later.
*/
#include "pan_solver.hpp"

#include "dune_model.hpp"
#include "nrmp_solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <utility>

namespace navoa {
namespace pan {
namespace {

constexpr int kFrames(int horizon) { return horizon + 1; }

int state_index(int row, int col, int cols) { return row * cols + col; }

bool same_size(const std::vector<float>& values, int count) {
    return count >= 0 && values.size() == static_cast<size_t>(count);
}

float frobenius(const float* left, const float* right, int count) {
    float sum = 0.f;
    for (int i = 0; i < count; ++i) {
        const float delta = left[i] - right[i];
        sum += delta * delta;
    }
    return std::sqrt(sum);
}

float cropped_norm(const float* current, int current_n, const float* previous, int previous_n, int rows,
                   int effect) {
    float sum = 0.f;
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < effect; ++col) {
            const float delta = current[row * current_n + col] - previous[row * previous_n + col];
            sum += delta * delta;
        }
    }
    return std::sqrt(sum);
}

struct Prepared {
    bool ok = false;
    std::string status;
    std::vector<float> A;
    std::vector<float> B;
    std::vector<float> C;
    std::vector<float> fa;
    std::vector<float> fb;
    std::vector<float> gamma_a;
    std::vector<float> gamma_b;
    navoa::nrmp::Input input;
};

Prepared prepare_nrmp(const Config& config, const Nominal& nominal, const float* mu, const float* lam,
                      const float* points, int edge, int point_count, bool have_lists) {
    Prepared prepared;
    const int horizon = config.horizon;
    const int frames = kFrames(horizon);
    const int state_cols = frames;
    const int state_count = kStateDim * state_cols;
    const int control_count = kControlDim * horizon;
    if (horizon <= 0 || config.nrmp_max_num < 0 || config.edge_dim <= 0 ||
        !same_size(nominal.nom_s, state_count) || !same_size(nominal.nom_u, control_count) ||
        !same_size(nominal.ref_s, state_count) || !same_size(nominal.ref_us, horizon) ||
        config.G.size() != static_cast<size_t>(config.edge_dim * 2) ||
        config.h.size() != static_cast<size_t>(config.edge_dim)) {
        prepared.status = "bad_shape";
        return prepared;
    }
    if (have_lists) {
        if (point_count <= 0 || edge != config.edge_dim || mu == nullptr || lam == nullptr || points == nullptr) {
            prepared.status = "bad_shape";
            return prepared;
        }
    }

    const float dt = config.dt;
    prepared.A.assign(static_cast<size_t>(horizon * 9), 0.f);
    prepared.B.assign(static_cast<size_t>(horizon * 6), 0.f);
    prepared.C.assign(static_cast<size_t>(horizon * 3), 0.f);
    for (int t = 0; t < horizon; ++t) {
        const float phi = nominal.nom_s[state_index(2, t, state_cols)];
        const float v = nominal.nom_u[state_index(0, t, horizon)];
        const float s_phi = std::sin(phi);
        const float c_phi = std::cos(phi);
        const float dt_t = dt;
        float* A = prepared.A.data() + static_cast<size_t>(t * 9);
        float* B = prepared.B.data() + static_cast<size_t>(t * 6);
        float* C = prepared.C.data() + static_cast<size_t>(t * 3);
        A[0] = 1.f;
        A[1] = 0.f;
        A[2] = (-v) * dt_t * s_phi;
        A[3] = 0.f;
        A[4] = 1.f;
        A[5] = (v * dt_t) * c_phi;
        A[6] = 0.f;
        A[7] = 0.f;
        A[8] = 1.f;
        B[0] = c_phi * dt_t;
        B[1] = 0.f;
        B[2] = s_phi * dt_t;
        B[3] = 0.f;
        B[4] = 0.f;
        B[5] = dt_t;
        C[0] = ((phi * v) * s_phi) * dt_t;
        C[1] = (((-phi) * v) * c_phi) * dt_t;
        C[2] = 0.f;
    }

    prepared.gamma_a.resize(static_cast<size_t>(state_count));
    prepared.gamma_b.resize(static_cast<size_t>(horizon));
    for (int i = 0; i < state_count; ++i) prepared.gamma_a[static_cast<size_t>(i)] = config.q_s * nominal.ref_s[static_cast<size_t>(i)];
    for (int t = 0; t < horizon; ++t) prepared.gamma_b[static_cast<size_t>(t)] = config.p_u * nominal.ref_us[static_cast<size_t>(t)];

    const int max_num = config.nrmp_max_num;
    prepared.fa.assign(static_cast<size_t>(horizon * max_num * 2), 0.f);
    prepared.fb.assign(static_cast<size_t>(horizon * max_num), 0.f);
    if (have_lists) {
        const int pn = std::min(point_count, max_num);
        for (int t = 0; t < horizon; ++t) {
            const int frame = t + 1;
            for (int i = 0; i < pn; ++i) {
                const float lam0 = lam[((frame * 2 + 0) * point_count) + i];
                const float lam1 = lam[((frame * 2 + 1) * point_count) + i];
                const float p0 = points[((frame * 2 + 0) * point_count) + i];
                const float p1 = points[((frame * 2 + 1) * point_count) + i];
                float dot_h = 0.f;
                for (int e = 0; e < edge; ++e) {
                    dot_h += mu[((frame * edge + e) * point_count) + i] * config.h[static_cast<size_t>(e)];
                }
                prepared.fa[static_cast<size_t>((t * max_num + i) * 2 + 0)] = lam0;
                prepared.fa[static_cast<size_t>((t * max_num + i) * 2 + 1)] = lam1;
                prepared.fb[static_cast<size_t>(t * max_num + i)] = (lam0 * p0 + lam1 * p1) + dot_h;
            }
            if (pn > 0) {
                const float fa0 = prepared.fa[static_cast<size_t>((t * max_num) * 2 + 0)];
                const float fa1 = prepared.fa[static_cast<size_t>((t * max_num) * 2 + 1)];
                const float fb0 = prepared.fb[static_cast<size_t>(t * max_num)];
                for (int i = pn; i < max_num; ++i) {
                    prepared.fa[static_cast<size_t>((t * max_num + i) * 2 + 0)] = fa0;
                    prepared.fa[static_cast<size_t>((t * max_num + i) * 2 + 1)] = fa1;
                    prepared.fb[static_cast<size_t>(t * max_num + i)] = fb0;
                }
            }
        }
    }

    auto promote = [](const std::vector<float>& source) {
        std::vector<double> out(source.size());
        for (size_t i = 0; i < source.size(); ++i) out[i] = static_cast<double>(source[i]);
        return out;
    };
    prepared.input.horizon = horizon;
    prepared.input.max_obstacles = max_num;
    prepared.input.nom_s = promote(nominal.nom_s);
    prepared.input.gamma_a = promote(prepared.gamma_a);
    prepared.input.gamma_b = promote(prepared.gamma_b);
    prepared.input.A = promote(prepared.A);
    prepared.input.B = promote(prepared.B);
    prepared.input.C = promote(prepared.C);
    prepared.input.fa = promote(prepared.fa);
    prepared.input.fb = promote(prepared.fb);
    prepared.input.q_s = static_cast<double>(config.q_s);
    prepared.input.p_u = static_cast<double>(config.p_u);
    prepared.input.eta = static_cast<double>(config.eta);
    prepared.input.d_min = static_cast<double>(config.d_min);
    prepared.input.d_max = static_cast<double>(config.d_max);
    prepared.input.bk = config.bk;
    prepared.input.ro_obs = config.ro_obs;
    prepared.input.speed_bound[0] = config.speed_bound[0];
    prepared.input.speed_bound[1] = config.speed_bound[1];
    prepared.input.acce_bound[0] = config.acce_bound[0];
    prepared.input.acce_bound[1] = config.acce_bound[1];
    prepared.ok = true;
    prepared.status = "prepared";
    return prepared;
}

std::vector<float> cast_solution(const std::vector<double>& values) {
    std::vector<float> out(values.size());
    for (size_t i = 0; i < values.size(); ++i) out[i] = static_cast<float>(values[i]);
    return out;
}

struct Flow {
    bool ok = false;
    bool no_obstacles = false;
    std::string status;
    int point_count = 0;
    std::vector<float> point_flow;
    std::vector<float> rotation;
    std::vector<float> obstacle_points;
};

Flow build_flow(const Config& config, const Nominal& nominal, const Obstacle& obstacle) {
    Flow flow;
    const int horizon = config.horizon;
    const int frames = kFrames(horizon);
    const int state_cols = frames;
    int count = obstacle.point_count;
    if (count <= 0 || obstacle.points.size() != static_cast<size_t>(2 * count) ||
        !same_size(nominal.nom_s, kStateDim * state_cols)) {
        flow.status = "bad_shape";
        return flow;
    }
    std::vector<float> points = obstacle.points;
    std::vector<float> velocity(static_cast<size_t>(2 * count), 0.f);
    if (obstacle.has_velocity) {
        if (obstacle.velocity.size() != static_cast<size_t>(2 * count)) {
            flow.status = "bad_shape";
            return flow;
        }
        velocity = obstacle.velocity;
    }

    /* Drop scan points that fall inside the robot's own footprint. The lidar
       sits inside the body and returns the body/pillars at close range; those
       map inside the body polygon {p : G@p <= h} and would otherwise crowd out
       the real obstacles that the top-NRMP points select for avoidance. A point
       is "inside" when every edge satisfies G@p - h <= 0; the margin keeps points
       just outside the boundary. */
    {
        const float theta = nominal.nom_s[static_cast<size_t>(state_index(2, 0, state_cols))];
        const float cos_t = std::cos(theta);
        const float sin_t = std::sin(theta);
        const float rx = nominal.nom_s[static_cast<size_t>(state_index(0, 0, state_cols))];
        const float ry = nominal.nom_s[static_cast<size_t>(state_index(1, 0, state_cols))];
        const int edge = config.edge_dim;
        const float margin = 0.02f;
        std::vector<float> kept_x;
        std::vector<float> kept_y;
        std::vector<float> kept_vx;
        std::vector<float> kept_vy;
        kept_x.reserve(static_cast<size_t>(count));
        kept_y.reserve(static_cast<size_t>(count));
        kept_vx.reserve(static_cast<size_t>(count));
        kept_vy.reserve(static_cast<size_t>(count));
        for (int j = 0; j < count; ++j) {
            const float dx = points[static_cast<size_t>(j)] - rx;
            const float dy = points[static_cast<size_t>(count + j)] - ry;
            const float bx = cos_t * dx + sin_t * dy;
            const float by = -sin_t * dx + cos_t * dy;
            bool inside = true;
            for (int e = 0; e < edge; ++e) {
                const float g = config.G[static_cast<size_t>(e) * 2] * bx +
                                config.G[static_cast<size_t>(e) * 2 + 1] * by -
                                config.h[static_cast<size_t>(e)];
                if (g > margin) {
                    inside = false;
                    break;
                }
            }
            if (inside) continue;
            kept_x.push_back(points[static_cast<size_t>(j)]);
            kept_y.push_back(points[static_cast<size_t>(count + j)]);
            kept_vx.push_back(velocity[static_cast<size_t>(j)]);
            kept_vy.push_back(velocity[static_cast<size_t>(count + j)]);
        }
        if (kept_x.empty()) {
            flow.no_obstacles = true;
            flow.ok = true;
            flow.status = "self_only";
            flow.point_count = 0;
            return flow;
        }
        const int kept_count = static_cast<int>(kept_x.size());
        std::vector<float> filtered_points(static_cast<size_t>(2 * kept_count));
        std::vector<float> filtered_velocity(static_cast<size_t>(2 * kept_count));
        for (int j = 0; j < kept_count; ++j) {
            filtered_points[static_cast<size_t>(j)] = kept_x[static_cast<size_t>(j)];
            filtered_points[static_cast<size_t>(kept_count + j)] = kept_y[static_cast<size_t>(j)];
            filtered_velocity[static_cast<size_t>(j)] = kept_vx[static_cast<size_t>(j)];
            filtered_velocity[static_cast<size_t>(kept_count + j)] = kept_vy[static_cast<size_t>(j)];
        }
        points.swap(filtered_points);
        velocity.swap(filtered_velocity);
        count = kept_count;
    }

    if (count > config.dune_max_num) {
        const std::vector<int> indices = decimation_indices(count, config.dune_max_num);
        if (static_cast<int>(indices.size()) != config.dune_max_num) {
            flow.status = "bad_shape";
            return flow;
        }
        std::vector<float> sampled_points(static_cast<size_t>(2 * config.dune_max_num));
        std::vector<float> sampled_velocity(static_cast<size_t>(2 * config.dune_max_num));
        for (int row = 0; row < 2; ++row) {
            for (int j = 0; j < config.dune_max_num; ++j) {
                const int source = indices[static_cast<size_t>(j)];
                sampled_points[static_cast<size_t>(row * config.dune_max_num + j)] =
                    points[static_cast<size_t>(row * count + source)];
                sampled_velocity[static_cast<size_t>(row * config.dune_max_num + j)] =
                    velocity[static_cast<size_t>(row * count + source)];
            }
        }
        points.swap(sampled_points);
        velocity.swap(sampled_velocity);
        count = config.dune_max_num;
    }

    flow.point_count = count;
    flow.point_flow.assign(static_cast<size_t>(frames * 2 * count), 0.f);
    flow.rotation.assign(static_cast<size_t>(frames * 4), 0.f);
    flow.obstacle_points.assign(static_cast<size_t>(frames * 2 * count), 0.f);
    const float dt = config.dt;
    for (int frame = 0; frame < frames; ++frame) {
        const float x = nominal.nom_s[state_index(0, frame, state_cols)];
        const float y = nominal.nom_s[state_index(1, frame, state_cols)];
        const float theta = nominal.nom_s[state_index(2, frame, state_cols)];
        const float c = std::cos(theta);
        const float s = std::sin(theta);
        const int rot = frame * 4;
        flow.rotation[static_cast<size_t>(rot + 0)] = c;
        flow.rotation[static_cast<size_t>(rot + 1)] = -s;
        flow.rotation[static_cast<size_t>(rot + 2)] = s;
        flow.rotation[static_cast<size_t>(rot + 3)] = c;
        const float step = static_cast<float>(frame);
        for (int j = 0; j < count; ++j) {
            const float vx = velocity[static_cast<size_t>(j)];
            const float vy = velocity[static_cast<size_t>(count + j)];
            const float ox = points[static_cast<size_t>(j)] + step * (vx * dt);
            const float oy = points[static_cast<size_t>(count + j)] + step * (vy * dt);
            const int dest = (frame * 2) * count + j;
            flow.obstacle_points[static_cast<size_t>(dest)] = ox;
            flow.obstacle_points[static_cast<size_t>(dest + count)] = oy;
            const float dx = ox - x;
            const float dy = oy - y;
            flow.point_flow[static_cast<size_t>(dest)] = c * dx + s * dy;
            flow.point_flow[static_cast<size_t>(dest + count)] = (-s) * dx + c * dy;
        }
    }
    flow.ok = true;
    flow.status = "ok";
    return flow;
}

}  // namespace

std::vector<int> decimation_indices(int n, int m) {
    if (m <= 0 || n <= 0) return {};
    if (m >= n) {
        std::vector<int> identity(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) identity[static_cast<size_t>(i)] = i;
        return identity;
    }
    std::vector<int> indices(static_cast<size_t>(m));
    const double step = static_cast<double>(n - 1) / static_cast<double>(m - 1);
    for (int i = 0; i < m; ++i) {
        const double value = step * static_cast<double>(i);
        indices[static_cast<size_t>(i)] = static_cast<int>(value);
    }
    indices.back() = n - 1;
    return indices;
}

struct Planner::ModelHolder {
    explicit ModelHolder(const std::string& path) : model(path) {}
    navoa::dune::Model model;
};

Planner::Planner(Config config) : config_(std::move(config)), model_(new ModelHolder(config_.model_path)) {}

Planner::~Planner() { delete model_; }

bool Planner::model_ready() const { return model_ != nullptr && model_->model.ready(); }

const std::string& Planner::model_status() const { return model_->model.init_status(); }

void Planner::reset() {
    memory_present_ = false;
    mem_s_.clear();
    mem_u_.clear();
    mem_mu_.clear();
    mem_lam_.clear();
    mem_frames_ = 0;
    mem_edge_ = 0;
    mem_n_ = 0;
    min_distance_ = std::numeric_limits<float>::infinity();
}

void Planner::set_distance_bounds(float d_min, float d_max) {
    config_.d_min = d_min;
    config_.d_max = d_max;
}

bool Planner::memory_present() const { return memory_present_; }

std::vector<float> Planner::memory_nom_s() const { return mem_s_; }

std::vector<float> Planner::memory_nom_u() const { return mem_u_; }

float Planner::min_distance() const { return min_distance_; }

ListSolve Planner::solve_with_lists(const ListInput& input) {
    ListSolve out;
    const bool have_lists = !input.mu.empty() || !input.lam.empty() || !input.sorted_points.empty();
    const int frames = kFrames(config_.horizon);
    if (have_lists) {
        const int count = input.point_count;
        const int edge = input.edge_dim;
        const bool shape_ok = count > 0 && edge == config_.edge_dim &&
                              input.mu.size() == static_cast<size_t>(frames * edge * count) &&
                              input.lam.size() == static_cast<size_t>(frames * 2 * count) &&
                              input.sorted_points.size() == static_cast<size_t>(frames * 2 * count);
        if (!shape_ok) {
            out.status = "bad_shape";
            return out;
        }
    }
    Prepared prepared = prepare_nrmp(config_, input.nominal, have_lists ? input.mu.data() : nullptr,
                                     have_lists ? input.lam.data() : nullptr,
                                     have_lists ? input.sorted_points.data() : nullptr, input.edge_dim,
                                     input.point_count, have_lists);
    out.A = prepared.A;
    out.B = prepared.B;
    out.C = prepared.C;
    out.fa = prepared.fa;
    out.fb = prepared.fb;
    out.gamma_a = prepared.gamma_a;
    out.gamma_b = prepared.gamma_b;
    if (!prepared.ok) {
        out.status = prepared.status;
        return out;
    }
    const navoa::nrmp::Result solved = navoa::nrmp::solve(prepared.input);
    out.setup_code = solved.setup_code;
    out.status = solved.status;
    out.publish = solved.publish;
    if (!solved.publish) return out;
    out.solver_v = solved.v;
    out.solver_w = solved.w;
    out.output_nom_s = cast_solution(solved.state);
    out.output_nom_u = cast_solution(solved.control);
    return out;
}

ForwardResult Planner::forward(const Nominal& nominal, const Obstacle& obstacle) {
    ForwardResult result;
    result.status = "not_run";
    /* Reset the closest-obstacle distance each forward. If DUNE does not run this
       round (no real obstacles, empty cloud, or an error), min_distance_ stays at
       infinity so the planner does not latch a stale collision stop. */
    min_distance_ = std::numeric_limits<float>::infinity();
    static int dbg_fwd = 0;
    if (dbg_fwd++ % 50 == 0) {
        fprintf(stderr, "[pan] fwd kind=%d n=%d model_ready=%d\n",
                static_cast<int>(obstacle.kind), obstacle.point_count, model_ready() ? 1 : 0);
    }
    const bool illegal = obstacle.kind == ObstacleKind::IllegalEmpty ||
                         (obstacle.kind == ObstacleKind::Points && obstacle.point_count <= 0);
    if (illegal) {
        result.publish = false;
        result.status = "illegal_empty_points";
        result.memory_present_after = memory_present_;
        result.failed_round = 0;
        RoundRecord round;
        round.index = 0;
        round.memory_before = memory_present_;
        round.memory_after = memory_present_;
        round.dune_status = "not_called";
        round.nrmp_status = "not_called";
        result.rounds.push_back(std::move(round));
        result.executed_rounds = 1;
        return result;
    }
    if (obstacle.kind == ObstacleKind::Points && !model_ready()) {
        result.publish = false;
        result.status = model_status();
        result.failed_round = 0;
        result.memory_present_after = memory_present_;
        return result;
    }

    Nominal current = nominal;
    for (int iter = 0; iter < config_.iter_num; ++iter) {
        RoundRecord round;
        round.index = iter;
        round.memory_before = memory_present_;
        round.input_nom_s = current.nom_s;
        round.input_nom_u = current.nom_u;

        std::vector<float> mu;
        std::vector<float> lam;
        std::vector<float> sorted_points;
        int point_count = 0;
        int edge = config_.edge_dim;
        bool have_lists = false;

        if (obstacle.kind == ObstacleKind::Points) {
            Flow flow = build_flow(config_, current, obstacle);
            if (flow.no_obstacles) {
                /* Every scan point was the robot's own body; run NRMP with no
                   obstacle constraints (the None branch). */
                round.dune_called = false;
                round.dune_status = flow.status;
                round.dune_calls = 0;
            } else {
                round.dune_called = true;
                round.point_flow = flow.point_flow;
                round.rotation = flow.rotation;
                round.obstacle_points = flow.obstacle_points;
                round.point_count = flow.point_count;
                if (!flow.ok) {
                    round.dune_status = flow.status;
                    round.memory_after = memory_present_;
                    result.rounds.push_back(std::move(round));
                    result.publish = false;
                    result.status = flow.status;
                    result.failed_round = iter;
                    result.executed_rounds = static_cast<int>(result.rounds.size());
                    result.memory_present_after = memory_present_;
                    return result;
                }
                navoa::dune::Input dune_input;
                dune_input.horizon = config_.horizon;
                dune_input.point_count = flow.point_count;
                dune_input.edge_dim = config_.edge_dim;
                dune_input.point_flow = flow.point_flow;
                dune_input.rotation = flow.rotation;
                dune_input.obstacle_points = flow.obstacle_points;
                dune_input.G = config_.G;
                dune_input.h = config_.h;
                const navoa::dune::Result dune = model_->model.forward(dune_input);
                round.dune_status = dune.status;
                round.dune_calls = dune.inference_calls;
                static int dbg_dune = 0;
                if (dbg_dune++ % 50 == 0) {
                    fprintf(stderr, "[pan] dune ok=%d status=%s calls=%d min=%.3f\n",
                            dune.ok ? 1 : 0, dune.status.c_str(), dune.inference_calls,
                            dune.ok ? dune.min_distance : -1.0f);
                }
                if (!dune.ok) {
                    round.memory_after = memory_present_;
                    result.rounds.push_back(std::move(round));
                    result.publish = false;
                    result.status = dune.status;
                    result.failed_round = iter;
                    result.executed_rounds = static_cast<int>(result.rounds.size());
                    result.memory_present_after = memory_present_;
                    return result;
                }
                min_distance_ = dune.min_distance;
                mu = dune.mu;
                lam = dune.lam;
                sorted_points = dune.sorted_points;
                point_count = flow.point_count;
                have_lists = true;
                round.mu = mu;
                round.lam = lam;
                round.sorted_points = sorted_points;
            }
        } else {
            round.dune_called = false;
            round.dune_status = "not_called";
            round.dune_calls = 0;
        }

        Prepared prepared = prepare_nrmp(config_, current, have_lists ? mu.data() : nullptr,
                                         have_lists ? lam.data() : nullptr,
                                         have_lists ? sorted_points.data() : nullptr, edge, point_count, have_lists);
        round.A = prepared.A;
        round.B = prepared.B;
        round.C = prepared.C;
        round.fa = prepared.fa;
        round.fb = prepared.fb;
        round.gamma_a = prepared.gamma_a;
        round.gamma_b = prepared.gamma_b;
        if (!prepared.ok) {
            round.nrmp_status = prepared.status;
            round.memory_after = memory_present_;
            result.rounds.push_back(std::move(round));
            result.publish = false;
            result.status = prepared.status;
            result.failed_round = iter;
            result.executed_rounds = static_cast<int>(result.rounds.size());
            result.memory_present_after = memory_present_;
            return result;
        }

        round.nrmp_called = true;
        const navoa::nrmp::Result solved = navoa::nrmp::solve(prepared.input);
        round.nrmp_publish = solved.publish;
        round.nrmp_status = solved.status;
        round.setup_code = solved.setup_code;
        round.solver_v = solved.v;
        round.solver_w = solved.w;
        if (!solved.publish) {
            round.state_updated = false;
            round.stop_checked = false;
            round.memory_after = memory_present_;
            result.rounds.push_back(std::move(round));
            result.publish = false;
            result.v = 0.0;
            result.w = 0.0;
            result.status = solved.status.empty() ? "nrmp_failed" : solved.status;
            result.failed_round = iter;
            result.executed_rounds = static_cast<int>(result.rounds.size());
            result.memory_present_after = memory_present_;
            return result;
        }

        round.output_nom_s = cast_solution(solved.state);
        round.output_nom_u = cast_solution(solved.control);
        const int state_count = kStateDim * kFrames(config_.horizon);
        const int control_count = kControlDim * config_.horizon;
        if (!same_size(round.output_nom_s, state_count) || !same_size(round.output_nom_u, control_count)) {
            round.state_updated = false;
            round.memory_after = memory_present_;
            result.rounds.push_back(std::move(round));
            result.publish = false;
            result.status = "bad_solution_shape";
            result.failed_round = iter;
            result.executed_rounds = static_cast<int>(result.rounds.size());
            result.memory_present_after = memory_present_;
            return result;
        }

        round.stop_checked = true;
        if (!memory_present_) {
            round.cold_start = true;
            round.stop = false;
            round.stop_diff = 0.f;
            round.stop_used_mu = false;
        } else {
            const float state_diff = frobenius(round.output_nom_s.data(), mem_s_.data(), state_count);
            const float control_diff = frobenius(round.output_nom_u.data(), mem_u_.data(), control_count);
            const int effect_limit = std::min(point_count, std::min(mem_n_, config_.nrmp_max_num));
            const bool empty_mu = !have_lists || mem_frames_ == 0 || mem_n_ == 0 || effect_limit <= 0;
            if (empty_mu) {
                round.stop_used_mu = false;
                round.stop_diff = state_diff * state_diff + control_diff * control_diff;
            } else {
                const int effect = std::min(point_count, std::min(mem_n_, config_.nrmp_max_num));
                const float effect_f = static_cast<float>(effect);
                const int mu_rows = kFrames(config_.horizon) * edge;
                const int lam_rows = kFrames(config_.horizon) * 2;
                const float mu_norm =
                    cropped_norm(mu.data(), point_count, mem_mu_.data(), mem_n_, mu_rows, effect);
                const float lam_norm =
                    cropped_norm(lam.data(), point_count, mem_lam_.data(), mem_n_, lam_rows, effect);
                const float mu_diff = mu_norm / effect_f;
                const float lam_diff = lam_norm / effect_f;
                round.stop_used_mu = true;
                round.stop_diff = mu_diff * mu_diff + lam_diff * lam_diff;
            }
            round.stop = round.stop_diff < config_.iter_threshold;
        }

        mem_s_ = round.output_nom_s;
        mem_u_ = round.output_nom_u;
        mem_mu_ = mu;
        mem_lam_ = lam;
        mem_frames_ = have_lists ? kFrames(config_.horizon) : 0;
        mem_edge_ = have_lists ? edge : 0;
        mem_n_ = have_lists ? point_count : 0;
        memory_present_ = true;
        round.state_updated = true;
        round.memory_after = true;

        current.nom_s = round.output_nom_s;
        current.nom_u = round.output_nom_u;
        result.rounds.push_back(std::move(round));
        if (result.rounds.back().stop) break;
    }

    const RoundRecord& last = result.rounds.back();
    result.publish = true;
    result.v = static_cast<double>(last.output_nom_u[0]);
    result.w = static_cast<double>(last.output_nom_u[static_cast<size_t>(config_.horizon)]);
    result.executed_rounds = static_cast<int>(result.rounds.size());
    result.failed_round = -1;
    result.memory_present_after = true;
    result.status = "solved";
    return result;
}

}  // namespace pan
}  // namespace navoa
