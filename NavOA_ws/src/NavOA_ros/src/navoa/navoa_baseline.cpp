/*
Fixed-input comparison for the new NavOA.forward fixtures.

These fixtures are not the frozen 14 PAN baselines. The 14 cases exercise
PAN horizon inputs and do not contain InitialPath or cur_vel_array.
*/
#include "navoa_planner.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

const char* kData = "/userdata/navoa_build/data";
const char* kBinary = "/userdata/navoa_build/navoa_baseline";
constexpr double kPathTol = 1e-8;
constexpr double kNominalTol = 1e-5;
constexpr double kCommandTol = 1e-3;

struct Meta {
    std::map<std::string, std::string> values;

    static Meta load(const std::string& path) {
        Meta meta;
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            const size_t split = line.find(' ');
            if (split == std::string::npos) meta.values[line] = "";
            else meta.values[line.substr(0, split)] = line.substr(split + 1);
        }
        return meta;
    }

    std::string get(const std::string& key, const std::string& fallback = "") const {
        const auto found = values.find(key);
        return found == values.end() ? fallback : found->second;
    }

    int integer(const std::string& key, int fallback = 0) const {
        const std::string text = get(key);
        if (text.empty()) return fallback;
        return std::stoi(text);
    }

    double number(const std::string& key, double fallback = 0.0) const {
        const std::string text = get(key);
        if (text.empty()) return fallback;
        return std::stod(text);
    }

    bool flag(const std::string& key) const { return integer(key, 0) != 0; }
};

struct Context {
    std::vector<std::string> failures;
    std::vector<std::string> notes;
    std::string cases;
    navoa::planner::Config config;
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
    out.setf(std::ios::scientific);
    out.precision(9);
    out << value;
    return out.str();
}

void require(Context& ctx, bool ok, const std::string& message) {
    if (!ok) ctx.failures.push_back(message);
}

std::vector<float> load_f32(const std::string& path, size_t count, Context& ctx, const std::string& label) {
    std::ifstream in(path, std::ios::binary);
    std::vector<float> data(count);
    if (count == 0) return data;
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(float)));
    if (!in) ctx.failures.push_back(label + " unreadable " + path);
    return data;
}

std::vector<double> load_f64(const std::string& path, size_t count, Context& ctx, const std::string& label) {
    std::ifstream in(path, std::ios::binary);
    std::vector<double> data(count);
    if (count == 0) return data;
    in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(double)));
    if (!in) ctx.failures.push_back(label + " unreadable " + path);
    return data;
}

double max_abs_d(const std::vector<double>& actual, const std::vector<double>& expected) {
    double worst = 0.0;
    const size_t count = std::min(actual.size(), expected.size());
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(actual[i]) && !std::isfinite(expected[i])) continue;
        worst = std::max(worst, std::fabs(actual[i] - expected[i]));
    }
    return worst;
}

double max_abs_f(const std::vector<float>& actual, const std::vector<float>& expected) {
    double worst = 0.0;
    const size_t count = std::min(actual.size(), expected.size());
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(actual[i]) && !std::isfinite(expected[i])) continue;
        worst = std::max(worst, std::fabs(static_cast<double>(actual[i]) - static_cast<double>(expected[i])));
    }
    return worst;
}

bool same_float(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && max_abs_f(a, b) == 0.0;
}

bool opposite(double actual, double expected) {
    return std::fabs(actual) > kCommandTol && std::fabs(expected) > kCommandTol && ((actual > 0.0) != (expected > 0.0));
}

std::string ldd_text() {
    std::string command = std::string("ldd ") + kBinary;
    FILE* pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) return "ldd failed";
    std::string text;
    char buffer[256];
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) text += buffer;
    pclose(pipe);
    return text;
}

void load_config(Context& ctx) {
    const Meta common = Meta::load(std::string(kData) + "/common.txt");
    const auto f32 = load_f32(std::string(kData) + "/common_f32.f32", 5, ctx, "common_f32");
    const auto f64 = load_f64(std::string(kData) + "/common_f64.f64", 14, ctx, "common_f64");
    if (f32.size() != 5 || f64.size() != 14) return;
    ctx.config.horizon = common.integer("horizon", 5);
    ctx.config.dt = f64[1];
    ctx.config.ref_speed = f64[0];
    ctx.config.interval = f64[2];
    ctx.config.arrive_threshold = f64[3];
    ctx.config.close_threshold = f64[4];
    ctx.config.max_tracking_distance = f64[5];
    ctx.config.collision_threshold = f64[6];
    ctx.config.arrive_index_threshold = common.integer("arrive_index", 3);
    ctx.config.ind_range = common.integer("ind_range", 30);
    ctx.config.loop = common.integer("loop", 0) != 0;
    ctx.config.pan.horizon = ctx.config.horizon;
    ctx.config.pan.dt = static_cast<float>(f64[1]);
    ctx.config.pan.iter_num = common.integer("iter_num", 2);
    ctx.config.pan.dune_max_num = common.integer("dune_max_num", 100);
    ctx.config.pan.nrmp_max_num = common.integer("nrmp_max_num", 10);
    ctx.config.pan.edge_dim = common.integer("edge", 4);
    ctx.config.pan.iter_threshold = static_cast<float>(f64[13]);
    ctx.config.pan.q_s = f32[0];
    ctx.config.pan.p_u = f32[1];
    ctx.config.pan.eta = f32[2];
    ctx.config.pan.d_min = f32[3];
    ctx.config.pan.d_max = f32[4];
    ctx.config.pan.bk = f64[7];
    ctx.config.pan.ro_obs = f64[8];
    ctx.config.pan.speed_bound[0] = f64[9];
    ctx.config.pan.speed_bound[1] = f64[10];
    ctx.config.pan.acce_bound[0] = f64[11];
    ctx.config.pan.acce_bound[1] = f64[12];
    const int edge = ctx.config.pan.edge_dim;
    ctx.config.pan.G = load_f32(std::string(kData) + "/G.f32", static_cast<size_t>(edge * 2), ctx, "G");
    ctx.config.pan.h = load_f32(std::string(kData) + "/h.f32", static_cast<size_t>(edge), ctx, "h");
    std::ifstream model(std::string(kData) + "/model.txt");
    std::getline(model, ctx.config.pan.model_path);
    require(ctx, std::fabs(ctx.config.ref_speed - 0.5) == 0.0, "effective ref_speed is not 0.5");
    require(ctx, std::fabs(common.number("yaml_ref_speed", 0.0) - 1.5) < 1e-12,
            "yaml ref_speed record is not 1.5");
    require(ctx, ctx.config.collision_threshold == -1.0, "production collision threshold is not -1");
    std::cout << "effective ref_speed " << ctx.config.ref_speed << " yaml " << common.get("yaml_ref_speed")
              << " interval " << ctx.config.interval << " dt " << ctx.config.dt << "\n";
}

void apply_setup(navoa::planner::Planner& planner, const std::string& dir, const Meta& meta, Context& ctx,
                 const std::string& name) {
    const std::string setup = meta.get("setup");
    if (setup == "goal") {
        const double start[3] = {meta.number("sx"), meta.number("sy"), meta.number("syaw")};
        const double goal[3] = {meta.number("gx"), meta.number("gy"), meta.number("gyaw")};
        planner.update_initial_path_from_goal(start, goal);
    } else if (setup == "waypoints") {
        const int count = meta.integer("nwp", 0);
        const auto raw = load_f64(dir + "/wp.f64", static_cast<size_t>(count * 3), ctx, name);
        std::vector<std::array<double, 3>> waypoints(static_cast<size_t>(count));
        for (int i = 0; i < count; ++i) {
            waypoints[static_cast<size_t>(i)] = {raw[static_cast<size_t>(3 * i)],
                                                  raw[static_cast<size_t>(3 * i + 1)],
                                                  raw[static_cast<size_t>(3 * i + 2)]};
        }
        planner.update_initial_path_from_waypoints(waypoints);
    } else if (setup == "points") {
        const int count = meta.integer("ninput", 0);
        const auto raw = load_f64(dir + "/path_input.f64", static_cast<size_t>(count * 4), ctx, name);
        std::vector<navoa::planner::Point> path(static_cast<size_t>(count));
        for (int i = 0; i < count; ++i) {
            path[static_cast<size_t>(i)] = {raw[static_cast<size_t>(4 * i)], raw[static_cast<size_t>(4 * i + 1)],
                                            raw[static_cast<size_t>(4 * i + 2)], raw[static_cast<size_t>(4 * i + 3)]};
        }
        planner.set_initial_path(path);
    }
}

navoa::pan::Obstacle make_obstacle(const std::string& dir, const Meta& meta, Context& ctx, const std::string& name) {
    navoa::pan::Obstacle obstacle;
    const int count = meta.integer("points", 0);
    if (count <= 0) {
        obstacle.kind = navoa::pan::ObstacleKind::None;
        return obstacle;
    }
    obstacle.kind = navoa::pan::ObstacleKind::Points;
    obstacle.point_count = count;
    obstacle.points = load_f32(dir + "/points.f32", static_cast<size_t>(2 * count), ctx, name);
    return obstacle;
}

void check_path(Context& ctx, const std::string& name, const std::string& label,
                const std::vector<double>& actual, const std::vector<double>& expected, bool note_only,
                double& worst) {
    worst = max_abs_d(actual, expected);
    const bool size_ok = actual.size() == expected.size();
    if (!size_ok || worst > kPathTol) {
        const std::string message = name + " " + label + " path diff " + num(worst) + " size " +
                                    std::to_string(actual.size()) + "/" + std::to_string(expected.size());
        if (note_only) ctx.notes.push_back(message);
        else ctx.failures.push_back(message);
    }
}

void run_case(Context& ctx, navoa::planner::Planner& planner, const std::string& name) {
    const std::string dir = std::string(kData) + "/cases/" + name;
    const Meta meta = Meta::load(dir + "/meta.txt");
    const std::string action = meta.get("action");
    const bool note_only = action == "nan";
    if (meta.flag("apply_setup")) apply_setup(planner, dir, meta, ctx, name);

    const auto interval_file = load_f64(dir + "/interval.f64", 1, ctx, name + " interval");
    if (interval_file.size() == 1) {
        const double gap = std::fabs(planner.interval() - interval_file[0]);
        require(ctx, gap <= 1e-12, name + " interval diff " + num(gap));
    }
    const int path_count = meta.integer("npath", 0);
    auto path_before = load_f64(dir + "/path_before.f64", static_cast<size_t>(path_count * 4), ctx, name);
    double path_before_diff = 0.0;
    check_path(ctx, name, "before", planner.path_points(), path_before, note_only, path_before_diff);

    const auto memory_s = planner.pan_memory_nom_s();
    const auto memory_u = planner.pan_memory_nom_u();
    const bool memory_before = planner.pan_memory_present();
    const float min_before = planner.min_distance();
    const auto vel_before = planner.cur_vel();
    const int rounds_before = 0;

    navoa::planner::Result result;
    if (action == "reset") {
        planner.reset();
        result.command_valid = false;
        result.status = "reset";
        result.arrive = planner.arrive_flag();
        result.stop = planner.stop_flag();
        result.point_index = planner.point_index();
        result.curve_index = planner.curve_index();
        result.last_valid_index = planner.last_valid_index();
        result.min_distance = planner.min_distance();
        result.pan_memory = planner.pan_memory_present();
    } else {
        if (meta.flag("set_bounds")) {
            planner.set_distance_bounds(static_cast<float>(meta.number("d_min")),
                                        static_cast<float>(meta.number("d_max")));
        }
        const auto state = load_f64(dir + "/state.f64", 3, ctx, name);
        if (state.size() != 3) return;
        result = planner.forward(state.data(), make_obstacle(dir, meta, ctx, name));
    }

    const bool safety = action == "fail" || action == "nan";
    if (safety) {
        require(ctx, !result.command_valid, name + " published a command");
        require(ctx, same_float(planner.cur_vel(), vel_before), name + " updated cur_vel");
        require(ctx, planner.pan_memory_present() == memory_before &&
                         same_float(planner.pan_memory_nom_s(), memory_s) &&
                         same_float(planner.pan_memory_nom_u(), memory_u),
                name + " updated PAN memory");
    }
    if (action == "fail") {
        require(ctx, meta.integer("python_returned", 1) == 0, name + " Python returned a command");
        if (!meta.get("python_exception").empty()) {
            ctx.notes.push_back(name + " Python " + meta.get("python_exception") + "; C++ status " + result.status +
                                ". Neither publishes nor updates cur_vel.");
        }
    }
    if (action == "nan") {
        const std::string python = meta.get("python_exception");
        ctx.notes.push_back(name + " safety difference: C++ status " + result.status + " command_valid false; Python " +
                            (python.empty() ? "returned a command" : python) + ". This is not claimed as equivalence.");
    }

    if (meta.flag("cur_vel_unchanged") && action != "nan" && action != "fail") {
        require(ctx, same_float(planner.cur_vel(), vel_before), name + " cur_vel changed");
    }
    if (meta.flag("memory_unchanged")) {
        require(ctx, planner.pan_memory_present() == memory_before && same_float(planner.pan_memory_nom_s(), memory_s) &&
                         same_float(planner.pan_memory_nom_u(), memory_u),
                name + " PAN memory changed");
    }
    if (meta.flag("min_unchanged")) {
        require(ctx, planner.min_distance() == min_before, name + " min_distance changed");
    }
    if (action == "reset") {
        require(ctx, planner.pan_memory_present() == memory_before, name + " reset cleared PAN memory presence");
        require(ctx, planner.min_distance() == min_before, name + " reset cleared min_distance");
        bool zeros = true;
        for (float value : planner.cur_vel()) zeros = zeros && value == 0.f;
        require(ctx, zeros, name + " reset did not zero cur_vel");
        require(ctx, !planner.arrive_flag() && !planner.stop_flag(), name + " reset left a flag set");
        require(ctx, planner.point_index() == 0 && planner.curve_index() == 0 && planner.last_valid_index() == 0,
                name + " reset left a path index");
    }

    auto path_after = load_f64(dir + "/path_after.f64", static_cast<size_t>(meta.integer("npath") * 4), ctx, name);
    double path_after_diff = 0.0;
    if (!(note_only && meta.integer("generate_called", 0) == 0)) {
        check_path(ctx, name, "after", planner.path_points(), path_after, note_only, path_after_diff);
    }
    if (action != "nan") {
        require(ctx, result.arrive == meta.flag("arrive"), name + " arrive flag");
        require(ctx, result.stop == meta.flag("stop"), name + " stop flag");
        require(ctx, result.point_index == meta.integer("point_index"), name + " point index");
        require(ctx, result.curve_index == meta.integer("curve_index"), name + " curve index");
        require(ctx, result.last_valid_index == meta.integer("last_valid"), name + " last valid index");
        require(ctx, result.pan_memory == meta.flag("pan_memory"), name + " PAN memory presence");
        const auto python_min = load_f32(dir + "/min.f32", 1, ctx, name + " min");
        if (python_min.size() == 1) {
            require(ctx, result.min_distance == python_min[0], name + " min_distance value");
        }
    }

    double nominal_diff = 0.0;
    if (meta.flag("has_nominal") && result.nominal_ready) {
        const int horizon = ctx.config.horizon;
        const auto nom_s = load_f32(dir + "/nom_s.f32", static_cast<size_t>(3 * (horizon + 1)), ctx, name);
        const auto nom_u = load_f32(dir + "/nom_u.f32", static_cast<size_t>(2 * horizon), ctx, name);
        const auto ref_s = load_f32(dir + "/ref_s.f32", static_cast<size_t>(3 * (horizon + 1)), ctx, name);
        const auto ref_us = load_f32(dir + "/ref_us.f32", static_cast<size_t>(horizon), ctx, name);
        nominal_diff = std::max(max_abs_f(result.nom_s, nom_s), max_abs_f(result.nom_u, nom_u));
        nominal_diff = std::max(nominal_diff, max_abs_f(result.ref_s, ref_s));
        nominal_diff = std::max(nominal_diff, max_abs_f(result.ref_us, ref_us));
        if (nominal_diff > kNominalTol || result.nom_s.size() != nom_s.size()) {
            const std::string message = name + " nominal/ref diff " + num(nominal_diff);
            if (note_only) ctx.notes.push_back(message);
            else ctx.failures.push_back(message);
        }
    } else if (meta.flag("has_nominal") && !note_only) {
        ctx.failures.push_back(name + " missing C++ nominal");
    }

    double command_diff = 0.0;
    const auto expected_vel = load_f32(dir + "/cur_vel.f32", planner.cur_vel().size(), ctx, name);
    const double vel_diff = max_abs_f(planner.cur_vel(), expected_vel);
    if (action != "nan" && action != "reset" && !meta.flag("cur_vel_unchanged")) {
        require(ctx, vel_diff <= kCommandTol, name + " cur_vel diff " + num(vel_diff));
    }
    if (action == "reset") {
        require(ctx, vel_diff == 0.0, name + " reset cur_vel is not the Python zero vector");
    }
    if (meta.flag("command_valid")) {
        require(ctx, result.command_valid, name + " command was not valid");
        const auto command = load_f64(dir + "/command.f64", 2, ctx, name);
        if (command.size() == 2) {
            command_diff = std::max(std::fabs(result.v - command[0]), std::fabs(result.w - command[1]));
            if (result.status == "arrive" || result.status == "stop") {
                require(ctx, result.v == 0.0 && result.w == 0.0 && command[0] == 0.0 && command[1] == 0.0,
                        name + " zero command is not exact");
            } else {
                require(ctx, command_diff <= kCommandTol, name + " command diff " + num(command_diff));
                require(ctx, !opposite(result.v, command[0]) && !opposite(result.w, command[1]),
                        name + " command sign differs");
            }
        }
    }

    const std::string attribution =
        nominal_diff > kNominalTol ? "initial_path" : (command_diff > 0.0 || vel_diff > 0.0 ? "osqp_vs_ecos" : "exact");
    std::ostringstream item;
    item << ",{\"name\":" << quote(name) << ",\"branch\":" << quote(meta.get("branch"))
         << ",\"action\":" << quote(action) << ",\"status\":" << quote(result.status)
         << ",\"command_valid\":" << (result.command_valid ? "true" : "false")
         << ",\"path_before\":" << num(path_before_diff) << ",\"path_after\":" << num(path_after_diff)
         << ",\"nominal\":" << num(nominal_diff) << ",\"command\":" << num(command_diff)
         << ",\"cur_vel\":" << num(vel_diff) << ",\"rounds\":" << result.pan_rounds
         << ",\"attribution\":" << quote(attribution) << "}";
    ctx.cases += item.str();
    std::cout << name << " " << meta.get("branch") << " status " << result.status << " path " << path_after_diff
              << " nominal " << nominal_diff << " command " << command_diff << " cur_vel " << vel_diff << "\n";
    (void)rounds_before;
}

}  // namespace

int main() {
    Context ctx;
    std::cout << "NavOA fixtures are separate from the frozen 14 PAN baselines.\n";
    load_config(ctx);
    std::ifstream groups(std::string(kData) + "/groups.txt");
    std::string line;
    while (std::getline(groups, line)) {
        if (line.empty()) continue;
        std::istringstream row(line);
        std::string group;
        std::string name;
        row >> group;
        std::vector<std::string> names;
        while (row >> name) names.push_back(name);
        if (names.empty()) continue;
        navoa::planner::Config config = ctx.config;
        const Meta first = Meta::load(std::string(kData) + "/cases/" + names.front() + "/meta.txt");
        config.collision_threshold = first.number("collision_threshold", config.collision_threshold);
        if (first.number("collision_threshold", -1.0) != -1.0) {
            ctx.notes.push_back(names.front() + " uses test-only collision_threshold " +
                                std::to_string(config.collision_threshold) +
                                ". Production threshold remains -1 and was not changed.");
        }
        navoa::planner::Planner planner(config);
        require(ctx, planner.model_ready(), group + " model " + planner.model_status());
        if (!planner.model_ready()) continue;
        std::cout << "group " << group << "\n";
        for (const std::string& item : names) run_case(ctx, planner, item);
    }

    const std::string deps = ldd_text();
    std::ofstream report("/userdata/navoa_build/navoa_report.json");
    report << "{\n  \"pass\": " << (ctx.failures.empty() ? "true" : "false") << ",\n  \"failures\": [";
    for (size_t i = 0; i < ctx.failures.size(); ++i) report << (i ? "," : "") << quote(ctx.failures[i]);
    report << "],\n  \"notes\": [";
    for (size_t i = 0; i < ctx.notes.size(); ++i) report << (i ? "," : "") << quote(ctx.notes[i]);
    report << "],\n  \"pan_baseline_14\": \"not used; those cases do not exercise NavOA.forward or InitialPath\",\n";
    report << "  \"cases\": [" << (ctx.cases.empty() ? "" : ctx.cases.substr(1)) << "],\n";
    report << "  \"ldd\": " << quote(deps) << "\n}\n";
    std::cout << "pass " << (ctx.failures.empty() ? "true" : "false") << " failures " << ctx.failures.size() << "\n";
    for (const std::string& failure : ctx.failures) std::cout << "FAIL " << failure << "\n";
    return ctx.failures.empty() ? 0 : 1;
}
