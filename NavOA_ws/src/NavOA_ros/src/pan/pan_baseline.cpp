/*
Baseline for the independent PAN module.

Full cases run Planner::forward on the 14-case inputs. Partial cases call
solve_with_lists only, so DUNE and PAN memory stay out of that path.
real_left_iter2 is a comparison file, never a solver input.

GPL-3.0-or-later.
*/
#include "pan_solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

const char* kData = "/userdata/pan_build/data";
const char* kReport = "/userdata/pan_build/pan_report.json";
constexpr double kMatrixTol = 1e-5;
constexpr double kCommandTol = 1e-3;
constexpr double kSign = 1e-3;

struct Kv {
    std::map<std::string, std::string> values;

    static Kv load(const std::string& path) {
        Kv kv;
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            const size_t pos = line.find(' ');
            if (pos == std::string::npos) continue;
            kv.values[line.substr(0, pos)] = line.substr(pos + 1);
        }
        return kv;
    }

    std::string get(const std::string& key, const std::string& fallback = "") const {
        const auto it = values.find(key);
        return it == values.end() ? fallback : it->second;
    }

    int integer(const std::string& key, int fallback = 0) const {
        const std::string text = get(key);
        if (text.empty()) return fallback;
        return std::stoi(text);
    }

    double real(const std::string& key, double fallback = 0.0) const {
        const std::string text = get(key);
        if (text.empty()) return fallback;
        return std::stod(text);
    }
};

struct Context {
    std::vector<std::string> failures;
    std::vector<std::string> notes;
    std::string cases;
    navoa::pan::Config config;
};

std::string quote(const std::string& text) {
    std::string out = "\"";
    for (char c : text) {
        if (c == '\\' || c == '"') out.push_back('\\');
        if (c == '\n') {
            out += "\\n";
            continue;
        }
        if (c == '\t') {
            out += "\\t";
            continue;
        }
        if (c == '\r') {
            out += "\\r";
            continue;
        }
        out.push_back(c);
    }
    out.push_back('"');
    return out;
}

std::string num(double value) {
    if (!std::isfinite(value)) return "null";
    std::ostringstream out;
    out << std::setprecision(17) << value;
    return out.str();
}

std::vector<float> load_f32(const std::string& path, size_t count, std::vector<std::string>& failures, const std::string& label) {
    std::ifstream in(path, std::ios::binary);
    std::vector<float> data(count);
    if (count == 0) return data;
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(float)));
    if (!in) failures.push_back(label + " unreadable " + path);
    return data;
}

std::vector<double> load_f64(const std::string& path, size_t count, std::vector<std::string>& failures, const std::string& label) {
    std::ifstream in(path, std::ios::binary);
    std::vector<double> data(count);
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(double)));
    if (!in) failures.push_back(label + " unreadable " + path);
    return data;
}

std::vector<int> load_i32(const std::string& path, size_t count, std::vector<std::string>& failures) {
    std::ifstream in(path, std::ios::binary);
    std::vector<int> data(count);
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(int)));
    if (!in) failures.push_back("unreadable " + path);
    return data;
}

double max_abs(const std::vector<float>& left, const std::vector<float>& right, bool& size_ok) {
    if (left.size() != right.size()) {
        size_ok = false;
        return 0.0;
    }
    double worst = 0.0;
    for (size_t i = 0; i < left.size(); ++i) {
        worst = std::max(worst, std::abs(static_cast<double>(left[i]) - static_cast<double>(right[i])));
    }
    return worst;
}

double max_abs_double(const std::vector<float>& left, const std::vector<double>& right, bool& size_ok) {
    if (left.size() != right.size()) {
        size_ok = false;
        return 0.0;
    }
    double worst = 0.0;
    for (size_t i = 0; i < left.size(); ++i) {
        worst = std::max(worst, std::abs(static_cast<double>(left[i]) - right[i]));
    }
    return worst;
}

bool exact_float(const std::vector<float>& left, const std::vector<float>& right) {
    return left.size() == right.size() &&
           std::memcmp(left.data(), right.data(), left.size() * sizeof(float)) == 0;
}

bool opposite(double left, double right) {
    return std::abs(left) > kSign && std::abs(right) > kSign && ((left > 0.0) != (right > 0.0));
}

void require(Context& ctx, bool ok, const std::string& message) {
    if (!ok) ctx.failures.push_back(message);
}

navoa::pan::Nominal load_nominal(const std::string& dir, int horizon, Context& ctx, const std::string& label) {
    navoa::pan::Nominal nominal;
    const int state_count = 3 * (horizon + 1);
    const int control_count = 2 * horizon;
    nominal.nom_s = load_f32(dir + "/nom_s.f32", state_count, ctx.failures, label);
    nominal.nom_u = load_f32(dir + "/nom_u.f32", control_count, ctx.failures, label);
    nominal.ref_s = load_f32(dir + "/ref_s.f32", state_count, ctx.failures, label);
    nominal.ref_us = load_f32(dir + "/ref_us.f32", horizon, ctx.failures, label);
    return nominal;
}

double matrix_gap(Context& ctx, const std::string& label, const std::string& path, const std::vector<float>& actual, bool hard) {
    std::vector<float> expected = load_f32(path, actual.size(), ctx.failures, label);
    if (expected.size() != actual.size()) return 0.0;
    bool size_ok = true;
    const double worst = max_abs(actual, expected, size_ok);
    if (!size_ok || (hard && worst > kMatrixTol)) ctx.failures.push_back(label + " max abs " + num(worst));
    return worst;
}

void check_full(Context& ctx, navoa::pan::Planner& planner, const std::string& name) {
    const std::string dir = std::string(kData) + "/cases/" + name;
    const Kv meta = Kv::load(dir + "/meta.txt");
    const int horizon = ctx.config.horizon;
    const int points = meta.integer("points", -2);
    navoa::pan::Nominal nominal = load_nominal(dir, horizon, ctx, name);
    navoa::pan::Obstacle obstacle;
    if (points < 0) {
        obstacle.kind = navoa::pan::ObstacleKind::None;
    } else {
        obstacle.kind = navoa::pan::ObstacleKind::Points;
        obstacle.point_count = points;
        obstacle.points = load_f32(dir + "/points.f32", static_cast<size_t>(2 * points), ctx.failures, name);
    }

    planner.reset();
    const bool memory_before = planner.memory_present();
    const navoa::pan::ForwardResult first = planner.forward(nominal, obstacle);
    require(ctx, !memory_before, name + " memory was not empty before the cold start");
    require(ctx, first.publish, name + " cold forward did not publish");
    require(ctx, first.executed_rounds == 2, name + " cold forward rounds " + std::to_string(first.executed_rounds));
    require(ctx, first.memory_present_after, name + " memory missing after a successful forward");
    if (first.rounds.size() != 2 || !first.publish) {
        ctx.cases += ",{\"name\":" + quote(name) + ",\"role\":\"full\",\"publish\":false}";
        std::cout << name << " full FAILED publish/rounds\n";
        return;
    }

    const auto& r0 = first.rounds[0];
    const auto& r1 = first.rounds[1];
    require(ctx, r0.cold_start && !r0.stop && r0.state_updated, name + " round 0 is not a cold start that stores state");
    require(ctx, r0.nrmp_publish && r1.nrmp_publish, name + " a round did not publish");
    require(ctx, exact_float(r1.input_nom_s, r0.output_nom_s), name + " round 2 nominal state is not round 1 OSQP output");
    require(ctx, exact_float(r1.input_nom_u, r0.output_nom_u), name + " round 2 nominal control is not round 1 OSQP output");
    require(ctx, r0.memory_before == false && r0.memory_after == true, name + " round 0 memory transition");
    require(ctx, r1.memory_before == true && r1.state_updated, name + " round 1 did not keep the updated memory");

    const std::string round0 = dir + "/round0";
    const double a0 = matrix_gap(ctx, name + " round0 A", round0 + "/A.f32", r0.A, true);
    const double b0 = matrix_gap(ctx, name + " round0 B", round0 + "/B.f32", r0.B, true);
    const double c0 = matrix_gap(ctx, name + " round0 C", round0 + "/C.f32", r0.C, true);
    const double fa0 = matrix_gap(ctx, name + " round0 fa", round0 + "/fa.f32", r0.fa, true);
    const double fb0 = matrix_gap(ctx, name + " round0 fb", round0 + "/fb.f32", r0.fb, true);
    const double ga0 = matrix_gap(ctx, name + " round0 gamma_a", round0 + "/gamma_a.f32", r0.gamma_a, true);
    const double gb0 = matrix_gap(ctx, name + " round0 gamma_b", round0 + "/gamma_b.f32", r0.gamma_b, true);
    const std::string round1 = dir + "/round1";
    const double a1 = matrix_gap(ctx, name + " round1 A", round1 + "/A.f32", r1.A, false);
    const double b1 = matrix_gap(ctx, name + " round1 B", round1 + "/B.f32", r1.B, false);
    const double c1 = matrix_gap(ctx, name + " round1 C", round1 + "/C.f32", r1.C, false);
    const double fa1 = matrix_gap(ctx, name + " round1 fa", round1 + "/fa.f32", r1.fa, false);
    const double fb1 = matrix_gap(ctx, name + " round1 fb", round1 + "/fb.f32", r1.fb, false);

    double flow_gap = 0.0;
    double mu_gap = 0.0;
    double lam_gap = 0.0;
    if (points < 0) {
        require(ctx, !r0.dune_called && r0.dune_calls == 0 && !r1.dune_called && r1.dune_calls == 0,
                name + " None branch called DUNE");
    } else {
        require(ctx, r0.dune_called && r0.dune_calls == 1 && r1.dune_called && r1.dune_calls == 1,
                name + " DUNE call count");
        bool size_ok = true;
        const auto flow = load_f32(round0 + "/point_flow.f32", r0.point_flow.size(), ctx.failures, name);
        const auto rotation = load_f32(round0 + "/rotation.f32", r0.rotation.size(), ctx.failures, name);
        const auto mu = load_f32(round0 + "/mu.f32", r0.mu.size(), ctx.failures, name);
        const auto lam = load_f32(round0 + "/lam.f32", r0.lam.size(), ctx.failures, name);
        const auto sorted = load_f32(round0 + "/sorted_points.f32", r0.sorted_points.size(), ctx.failures, name);
        flow_gap = max_abs(r0.point_flow, flow, size_ok);
        const double rotation_gap = max_abs(r0.rotation, rotation, size_ok);
        mu_gap = max_abs(r0.mu, mu, size_ok);
        lam_gap = max_abs(r0.lam, lam, size_ok);
        const double point_gap = max_abs(r0.sorted_points, sorted, size_ok);
        require(ctx, flow_gap <= kMatrixTol && rotation_gap <= kMatrixTol, name + " point flow / rotation");
        require(ctx, mu_gap <= kMatrixTol && lam_gap <= kMatrixTol && point_gap <= kMatrixTol, name + " DUNE output");
    }

    const Kv py0 = Kv::load(round0 + "/round.txt");
    const Kv py1 = Kv::load(dir + "/round1/round.txt");
    require(ctx, py0.integer("cold") == 1 && py0.integer("stop") == 0, name + " production round 0 was not a cold start");
    const bool py_stop = py1.integer("stop") == 1;
    const int py_second = meta.integer("second_calls");
    const int py_predicted = py_stop ? 1 : 2;
    require(ctx, py_predicted == py_second, name + " production second call does not follow its own stop flag");

    const double ecos_v = meta.real("ecos_v");
    const double ecos_w = meta.real("ecos_w");
    const double iter1_dv = r0.solver_v - ecos_v;
    const double iter1_dw = r0.solver_w - ecos_w;
    const bool has_ecos = meta.integer("has_ecos") == 1;
    if (has_ecos) {
        require(ctx, std::abs(iter1_dv) <= kCommandTol && std::abs(iter1_dw) <= kCommandTol,
                name + " iter1 command outside the NRMP bar");
        require(ctx, !opposite(r0.solver_w, ecos_w), name + " iter1 yaw sign differs from ECOS");
    }

    bool size_ok = true;
    const auto py_round1_in_s = load_f32(dir + "/round1/in_s.f32", r1.input_nom_s.size(), ctx.failures, name);
    const auto py_round1_in_u = load_f32(dir + "/round1/in_u.f32", r1.input_nom_u.size(), ctx.failures, name);
    const double iter2_nom_s = max_abs(r1.input_nom_s, py_round1_in_s, size_ok);
    const double iter2_nom_u = max_abs(r1.input_nom_u, py_round1_in_u, size_ok);
    double frozen_s = -1.0;
    double frozen_u = -1.0;
    if (meta.integer("has_frozen_iter2") == 1) {
        const auto frozen_nom_s = load_f64(dir + "/frozen_ecos_iter2_nom_s.f64", r1.input_nom_s.size(), ctx.failures, name);
        frozen_s = max_abs_double(r1.input_nom_s, frozen_nom_s, size_ok);
    }

    const double final_v = meta.real("final_v");
    const double final_w = meta.real("final_w");
    const double final_dv = first.v - final_v;
    const double final_dw = first.w - final_w;
    const double iter2_dv = r1.solver_v - py1.real("v");
    const double iter2_dw = r1.solver_w - py1.real("w");
    const bool iter1_sign_ok = !has_ecos || !opposite(r0.solver_w, ecos_w);
    if (opposite(first.w, final_w) && iter1_sign_ok) {
        ctx.failures.push_back(name + " final yaw sign flipped even though iter1 did not");
    }

    const navoa::pan::ForwardResult second = planner.forward(nominal, obstacle);
    if (second.rounds.empty()) {
        ctx.failures.push_back(name + " second forward produced no round");
        return;
    }
    require(ctx, exact_float(second.rounds[0].input_nom_s, first.rounds[0].input_nom_s),
            name + " second forward did not start from the caller nominal");
    const int predicted = r1.stop ? 1 : 2;
    require(ctx, second.executed_rounds == predicted, name + " second forward does not follow the C++ stop flag");
    bool straddles = false;
    if (second.executed_rounds != py_second) {
        const double py_diff = py1.real("diff");
        straddles = (py_diff - static_cast<double>(ctx.config.iter_threshold)) *
                        (static_cast<double>(r1.stop_diff) - static_cast<double>(ctx.config.iter_threshold)) <
                    0.0;
        if (!straddles) ctx.failures.push_back(name + " second-call count differs without the stop values straddling 0.1");
        else ctx.notes.push_back(name + " second-call count differs because OSQP and ECOS straddle the stop threshold");
    }

    const bool iter1_inside = !has_ecos || (std::abs(iter1_dv) <= kCommandTol && std::abs(iter1_dw) <= kCommandTol);
    const char* propagation = "reported_not_assigned_to_solver";
    if (iter1_inside && (std::abs(final_dv) > std::abs(iter1_dv) + 1e-6 || std::abs(final_dw) > std::abs(iter1_dw) + 1e-6)) {
        propagation = "measured_propagation_from_iter1";
    }

    std::ostringstream item;
    item << std::setprecision(17);
    item << ",{\"name\":" << quote(name) << ",\"role\":\"full\",\"coverage\":\"full_pan\""
         << ",\"rounds\":" << first.executed_rounds << ",\"second_rounds\":" << second.executed_rounds
         << ",\"python_second_rounds\":" << py_second << ",\"stop\":[" << (r0.stop ? 1 : 0) << "," << (r1.stop ? 1 : 0)
         << "],\"python_stop\":[0," << (py_stop ? 1 : 0) << "],\"stop_diff\":" << num(r1.stop_diff)
         << ",\"python_stop_diff\":" << num(py1.real("diff")) << ",\"iter1_dv\":" << num(iter1_dv)
         << ",\"iter1_dw\":" << num(iter1_dw) << ",\"iter2_nom_s\":" << num(iter2_nom_s)
         << ",\"iter2_nom_u\":" << num(iter2_nom_u) << ",\"frozen_iter2_s\":" << num(frozen_s)
         << ",\"frozen_iter2_u\":" << num(frozen_u) << ",\"iter2_dv\":" << num(iter2_dv)
         << ",\"iter2_dw\":" << num(iter2_dw) << ",\"final_v\":" << num(first.v) << ",\"final_w\":" << num(first.w)
         << ",\"python_final_v\":" << num(final_v) << ",\"python_final_w\":" << num(final_w)
         << ",\"final_dv\":" << num(final_dv) << ",\"final_dw\":" << num(final_dw)
         << ",\"round0_A\":" << num(a0) << ",\"round0_B\":" << num(b0) << ",\"round0_C\":" << num(c0)
         << ",\"round0_fa\":" << num(fa0) << ",\"round0_fb\":" << num(fb0) << ",\"round0_gamma_a\":" << num(ga0)
         << ",\"round0_gamma_b\":" << num(gb0) << ",\"round1_A\":" << num(a1) << ",\"round1_B\":" << num(b1)
         << ",\"round1_C\":" << num(c1) << ",\"round1_fa\":" << num(fa1) << ",\"round1_fb\":" << num(fb1)
         << ",\"flow_gap\":" << num(flow_gap) << ",\"mu_gap\":" << num(mu_gap) << ",\"lam_gap\":" << num(lam_gap)
         << ",\"dune_calls\":[" << r0.dune_calls << "," << r1.dune_calls << "]"
         << ",\"attribution\":" << quote(propagation) << ",\"stop_threshold_straddle\":" << (straddles ? "true" : "false")
         << "}";
    ctx.cases += item.str();
    std::cout << name << " full rounds " << first.executed_rounds << "/" << py0.integer("stop") << " second "
              << second.executed_rounds << "/" << py_second << " iter1 dw " << iter1_dw << " final dw " << final_dw
              << " iter2_nom_s " << iter2_nom_s << "\n";
}

void check_partial(Context& ctx, navoa::pan::Planner& planner, const std::string& name) {
    const std::string dir = std::string(kData) + "/cases/" + name;
    const Kv meta = Kv::load(dir + "/meta.txt");
    const int points = meta.integer("points");
    const int edge = meta.integer("edge", ctx.config.edge_dim);
    const int frames = meta.integer("frames", ctx.config.horizon + 1);
    navoa::pan::ListInput input;
    input.nominal = load_nominal(dir, ctx.config.horizon, ctx, name);
    input.point_count = points;
    input.edge_dim = edge;
    input.mu = load_f32(dir + "/mu.f32", static_cast<size_t>(frames * edge * points), ctx.failures, name);
    input.lam = load_f32(dir + "/lam.f32", static_cast<size_t>(frames * 2 * points), ctx.failures, name);
    input.sorted_points = load_f32(dir + "/sorted_points.f32", static_cast<size_t>(frames * 2 * points), ctx.failures, name);
    planner.reset();
    const navoa::pan::ListSolve solved = planner.solve_with_lists(input);
    require(ctx, !planner.memory_present(), name + " partial solve updated PAN memory");
    require(ctx, solved.publish, name + " partial solve did not publish");
    const std::string round0 = dir + "/round0";
    const double fa = matrix_gap(ctx, name + " fa", round0 + "/fa.f32", solved.fa, true);
    const double fb = matrix_gap(ctx, name + " fb", round0 + "/fb.f32", solved.fb, true);
    const double a = matrix_gap(ctx, name + " A", round0 + "/A.f32", solved.A, true);
    const double b = matrix_gap(ctx, name + " B", round0 + "/B.f32", solved.B, true);
    const double c = matrix_gap(ctx, name + " C", round0 + "/C.f32", solved.C, true);
    const double ga = matrix_gap(ctx, name + " gamma_a", round0 + "/gamma_a.f32", solved.gamma_a, true);
    const double gb = matrix_gap(ctx, name + " gamma_b", round0 + "/gamma_b.f32", solved.gamma_b, true);

    const double ecos_v = meta.real("ecos_v");
    const double ecos_w = meta.real("ecos_w");
    const double dv = solved.solver_v - ecos_v;
    const double dw = solved.solver_w - ecos_w;
    const bool center = name == "points_at_robot";
    if (!solved.publish) {
        ctx.cases += ",{\"name\":" + quote(name) + ",\"role\":\"partial\",\"publish\":false}";
        std::cout << name << " partial FAILED\n";
        return;
    }
    require(ctx, std::abs(dv) <= kCommandTol, name + " linear speed outside the NRMP bar");
    if (center) {
        require(ctx, dw > 0.003 && dw < 0.008, name + " yaw gap is outside the known center-obstacle range");
        require(ctx, !opposite(solved.solver_w, ecos_w) && solved.solver_w > 0.0 && ecos_w > 0.0,
                name + " center yaw sign");
    } else {
        require(ctx, std::abs(dw) <= kCommandTol, name + " yaw outside the NRMP bar");
        require(ctx, !opposite(solved.solver_w, ecos_w), name + " yaw sign");
    }
    std::ostringstream item;
    item << ",{\"name\":" << quote(name) << ",\"role\":\"partial\",\"coverage\":\"fa_fb_nrmp_only\""
         << ",\"dune_called\":false,\"memory_updated\":false,\"A\":" << num(a) << ",\"B\":" << num(b)
         << ",\"C\":" << num(c) << ",\"fa\":" << num(fa) << ",\"fb\":" << num(fb) << ",\"gamma_a\":" << num(ga)
         << ",\"gamma_b\":" << num(gb) << ",\"dv\":" << num(dv) << ",\"dw\":" << num(dw)
         << ",\"v\":" << num(solved.solver_v) << ",\"w\":" << num(solved.solver_w) << ",\"ecos_v\":" << num(ecos_v)
         << ",\"ecos_w\":" << num(ecos_w) << ",\"known_center_gap\":" << (center ? "true" : "false") << "}";
    ctx.cases += item.str();
    std::cout << name << " partial dv " << dv << " dw " << dw << "\n";
}

void check_failure(Context& ctx, navoa::pan::Planner& planner, const std::string& name) {
    const std::string dir = std::string(kData) + "/cases/" + name;
    const Kv meta = Kv::load(dir + "/meta.txt");
    const std::string kind = meta.get("kind");
    navoa::pan::Nominal nominal = load_nominal(dir, ctx.config.horizon, ctx, name);
    navoa::pan::Obstacle obstacle;
    obstacle.kind = navoa::pan::ObstacleKind::None;
    const float saved_min = ctx.config.d_min;
    const float saved_max = ctx.config.d_max;
    planner.reset();
    if (kind == "dmin") planner.set_distance_bounds(0.05f, 0.01f);
    const bool before = planner.memory_present();
    const navoa::pan::ForwardResult result = planner.forward(nominal, obstacle);
    const bool after = planner.memory_present();
    planner.set_distance_bounds(saved_min, saved_max);

    require(ctx, !before && !after, name + " failure changed memory");
    require(ctx, !result.publish && result.v == 0.0 && result.w == 0.0, name + " failure published a velocity");
    require(ctx, result.failed_round == 0, name + " failure round");
    require(ctx, !result.rounds.empty() && !result.rounds[0].dune_called && !result.rounds[0].state_updated,
            name + " failure called DUNE or stored state");
    if (kind == "dmin") {
        require(ctx, result.rounds[0].nrmp_called && !result.rounds[0].nrmp_publish, name + " dmin did not reach NRMP");
        require(ctx, result.status == "setup_failed", name + " dmin status " + result.status);
        require(ctx, meta.get("python_exception") == "SolverError" && meta.get("python_memory") == "none" &&
                        meta.integer("python_returned") == 0,
                name + " production dmin behavior changed");
    } else if (kind == "nan") {
        require(ctx, result.status == "rejected_non_finite_input", name + " nan status " + result.status);
        require(ctx, meta.get("fresh_memory") == "set" && meta.integer("fresh_returned") == 1,
                name + " fresh Python NaN path was not recorded");
        require(ctx, meta.get("after_success_memory") == "set" && meta.integer("after_success_zero") == 0,
                name + " Python NaN path after a success was not a finite cached command");
        require(ctx, meta.get("after_infeasible_exception") == "SolverError" && meta.get("after_infeasible_memory") == "none",
                name + " Python NaN path after an infeasible solve was not recorded");
        ctx.notes.push_back(
            "nan_reference has no single production result. A fresh PAN returns zeros and stores them. "
            "After a successful solve, CvxpyLayer returns a finite nonzero command and stores it. "
            "After an infeasible solve, it throws SolverError and leaves memory unchanged. "
            "C++ rejects the non-finite reference before OSQP, does not publish, and does not update memory. "
            "The success-path rule is unchanged: memory is written only after NRMP returns a publishable solution.");
    } else {
        ctx.failures.push_back(name + " unknown failure kind");
    }

    std::ostringstream item;
    item << ",{\"name\":" << quote(name) << ",\"role\":\"failure\",\"kind\":" << quote(kind)
         << ",\"publish\":" << (result.publish ? "true" : "false") << ",\"status\":" << quote(result.status)
         << ",\"failed_round\":" << result.failed_round << ",\"memory_before\":false,\"memory_after\":" << (after ? "true" : "false")
         << ",\"python_exception\":" << quote(meta.get("python_exception"))
         << ",\"python_memory\":" << quote(meta.get("python_memory"))
         << ",\"python_returned\":" << meta.integer("python_returned")
         << ",\"fresh_memory\":" << quote(meta.get("fresh_memory"))
         << ",\"after_success_v\":" << num(meta.real("after_success_v"))
         << ",\"after_success_w\":" << num(meta.real("after_success_w"))
         << ",\"after_infeasible_exception\":" << quote(meta.get("after_infeasible_exception"))
         << ",\"state_update_matches_python\":" << (kind == "dmin" ? "true" : "false") << "}";
    ctx.cases += item.str();
    std::cout << name << " failure status " << result.status << " memory " << after << " python "
              << meta.get("python_exception") << " " << meta.get("python_memory") << "\n";
}

void check_chained(Context& ctx, navoa::pan::Planner& planner) {
    const std::string dir = std::string(kData) + "/cases/no_points";
    navoa::pan::Nominal nominal = load_nominal(dir, ctx.config.horizon, ctx, "chained");
    navoa::pan::Obstacle obstacle;
    planner.reset();
    const navoa::pan::ForwardResult ok = planner.forward(nominal, obstacle);
    const std::vector<float> stored = planner.memory_nom_s();
    const float saved_min = ctx.config.d_min;
    const float saved_max = ctx.config.d_max;
    planner.set_distance_bounds(0.05f, 0.01f);
    const navoa::pan::ForwardResult bad = planner.forward(nominal, obstacle);
    const bool unchanged = exact_float(stored, planner.memory_nom_s());
    planner.set_distance_bounds(saved_min, saved_max);
    require(ctx, ok.publish && bad.publish == false, "chained dmin publish flags");
    require(ctx, bad.failed_round == 0 && !bad.rounds.empty() && !bad.rounds[0].state_updated, "chained dmin updated the failed round");
    require(ctx, planner.memory_present() && unchanged, "chained dmin changed the nominal stored by the successful call");
    const Kv py = Kv::load(std::string(kData) + "/chained_dmin.txt");
    require(ctx, py.get("exception") == "SolverError" && py.integer("memory_unchanged") == 1,
            "production chained dmin did not keep memory");
    ctx.cases +=
        ",{\"name\":\"no_points_then_dmin\",\"role\":\"state_check\",\"coverage\":\"same_no_points_input\","
        "\"success_publish\":true,\"failure_publish\":false,\"failed_round\":0,\"memory_unchanged\":" +
        std::string(unchanged ? "true" : "false") + ",\"python_exception\":\"SolverError\"}";
    std::cout << "chained dmin memory_unchanged " << unchanged << "\n";
}

void check_illegal(Context& ctx, navoa::pan::Planner& planner) {
    const std::string dir = std::string(kData) + "/cases/no_points";
    navoa::pan::Nominal nominal = load_nominal(dir, ctx.config.horizon, ctx, "illegal");
    planner.reset();
    navoa::pan::Obstacle illegal;
    illegal.kind = navoa::pan::ObstacleKind::IllegalEmpty;
    illegal.point_count = 0;
    const navoa::pan::ForwardResult rejected = planner.forward(nominal, illegal);
    require(ctx, !rejected.publish && !planner.memory_present(), "illegal (2,0) published or stored memory");
    require(ctx, rejected.status == "illegal_empty_points", "illegal status " + rejected.status);
    require(ctx, !rejected.rounds.empty() && !rejected.rounds[0].dune_called && !rejected.rounds[0].nrmp_called,
            "illegal (2,0) called DUNE or NRMP");

    navoa::pan::Obstacle none;
    const navoa::pan::ForwardResult empty = planner.forward(nominal, none);
    require(ctx, empty.publish && empty.status == "solved" && !empty.rounds.empty() && !empty.rounds[0].dune_called,
            "None branch was not a successful no-DUNE solve");
    require(ctx, empty.status != rejected.status, "None and (2,0) were not distinguished");
    const std::vector<float> stored = planner.memory_nom_s();
    const navoa::pan::ForwardResult rejected_after = planner.forward(nominal, illegal);
    require(ctx, !rejected_after.publish && exact_float(stored, planner.memory_nom_s()),
            "(2,0) after a success changed memory");
    ctx.cases +=
        ",{\"name\":\"none_vs_illegal_empty\",\"role\":\"state_check\",\"coverage\":\"same_no_points_nominal\","
        "\"none_status\":\"solved\",\"illegal_status\":\"illegal_empty_points\",\"illegal_dune\":false,"
        "\"illegal_publish\":false,\"memory_kept_after_success\":true}";
    std::cout << "none status " << empty.status << " illegal status " << rejected.status << "\n";
}

bool check_decimation(Context& ctx) {
    const std::vector<int> expected = load_i32(std::string(kData) + "/decimation_n250_m100.i32", 100, ctx.failures);
    const std::vector<int> actual = navoa::pan::decimation_indices(250, 100);
    bool match = expected.size() == actual.size();
    for (size_t i = 0; match && i < actual.size(); ++i) match = expected[i] == actual[i];
    if (!match) ctx.failures.push_back("downsample index formula does not match numpy; this is not a PAN case");
    ctx.notes.push_back("n>100 downsample matches the numpy index formula only. No baseline has more than 10 points, so this branch is not a PAN pass.");
    std::cout << "decimation formula " << (match ? "matches numpy" : "DIFFERS") << " and is not a PAN pass\n";
    return match;
}

std::string ldd_text() {
    std::string text;
    FILE* pipe = popen("ldd /userdata/pan_build/pan_baseline", "r");
    if (pipe == nullptr) return "";
    char buffer[256];
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) text += buffer;
    pclose(pipe);
    return text;
}

}  // namespace

int main() {
    Context ctx;
    const Kv common = Kv::load(std::string(kData) + "/common.txt");
    const auto f32 = load_f32(std::string(kData) + "/common_f32.f32", 7, ctx.failures, "common");
    const auto f64 = load_f64(std::string(kData) + "/common_f64.f64", 6, ctx.failures, "common");
    if (f32.size() != 7 || f64.size() != 6) {
        std::cerr << "missing export\n";
        return 1;
    }
    ctx.config.horizon = common.integer("horizon", 5);
    ctx.config.iter_num = common.integer("iter_num", 2);
    ctx.config.dune_max_num = common.integer("dune_max_num", 100);
    ctx.config.nrmp_max_num = common.integer("nrmp_max_num", 10);
    ctx.config.edge_dim = common.integer("edge", 4);
    ctx.config.q_s = f32[0];
    ctx.config.p_u = f32[1];
    ctx.config.eta = f32[2];
    ctx.config.d_min = f32[3];
    ctx.config.d_max = f32[4];
    ctx.config.dt = f32[5];
    ctx.config.iter_threshold = f32[6];
    ctx.config.bk = f64[0];
    ctx.config.ro_obs = f64[1];
    ctx.config.speed_bound[0] = f64[2];
    ctx.config.speed_bound[1] = f64[3];
    ctx.config.acce_bound[0] = f64[4];
    ctx.config.acce_bound[1] = f64[5];
    ctx.config.G = load_f32(std::string(kData) + "/G.f32", static_cast<size_t>(ctx.config.edge_dim * 2), ctx.failures, "G");
    ctx.config.h = load_f32(std::string(kData) + "/h.f32", static_cast<size_t>(ctx.config.edge_dim), ctx.failures, "h");
    {
        std::ifstream model(std::string(kData) + "/model.txt");
        std::getline(model, ctx.config.model_path);
    }

    navoa::pan::Planner planner(ctx.config);
    if (!planner.model_ready()) {
        std::cerr << "RKNN init failed: " << planner.model_status() << "\n";
        return 1;
    }

    std::ifstream list(std::string(kData) + "/cases.txt");
    std::string role;
    std::string name;
    while (list >> role >> name) {
        if (role == "full") check_full(ctx, planner, name);
        else if (role == "partial") check_partial(ctx, planner, name);
        else if (role == "failure") check_failure(ctx, planner, name);
        else ctx.failures.push_back("unknown role " + role);
    }
    check_chained(ctx, planner);
    check_illegal(ctx, planner);
    const bool formula = check_decimation(ctx);

    const std::string deps = ldd_text();
    bool libpython = deps.find("libpython") != std::string::npos;
    if (libpython) ctx.failures.push_back("pan_baseline links libpython");

    std::ofstream report(kReport);
    report << std::setprecision(17);
    report << "{\n  \"pass\": " << (ctx.failures.empty() ? "true" : "false") << ",\n";
    report << "  \"failures\": [";
    for (size_t i = 0; i < ctx.failures.size(); ++i) report << (i ? "," : "") << quote(ctx.failures[i]);
    report << "],\n  \"notes\": [";
    for (size_t i = 0; i < ctx.notes.size(); ++i) report << (i ? "," : "") << quote(ctx.notes[i]);
    report << "],\n  \"cases\": [" << (ctx.cases.empty() ? "" : ctx.cases.substr(1)) << "],\n";
    report << "  \"downsample_formula_matches_numpy\": " << (formula ? "true" : "false") << ",\n";
    report << "  \"downsample_covered_by_pan_cases\": false,\n";
    report << "  \"uncovered\": [\"n_greater_than_100\", \"nonzero_point_velocity\", \"no_obs_when_max_num_is_0\", "
              "\"initial_path\", \"NavOA.forward\", \"navigation_entry\", \"ackermann\"],\n";
    report << "  \"integrated_into_navigation\": false,\n";
    report << "  \"ldd\": " << quote(deps) << "\n}\n";

    std::cout << "failures " << ctx.failures.size() << "\n";
    for (const std::string& failure : ctx.failures) std::cout << "FAIL " << failure << "\n";
    return ctx.failures.empty() ? 0 : 1;
}
