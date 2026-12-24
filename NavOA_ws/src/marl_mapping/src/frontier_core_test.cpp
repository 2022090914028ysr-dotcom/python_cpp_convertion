#include "marl_mapping/frontier_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

int g_checks = 0;
int g_fails = 0;

void expect(bool ok, const std::string& text) {
    ++g_checks;
    if (!ok) {
        ++g_fails;
        std::cerr << "FAIL " << text << "\n";
    }
}

bool near(double left, double right) {
    return std::abs(left - right) <= 1e-9;
}

std::vector<std::string> tokens_of(const std::string& line) {
    std::stringstream stream(line);
    std::vector<std::string> tokens;
    std::string token;
    while (stream >> token) {
        tokens.push_back(token);
    }
    return tokens;
}

struct ExpectedFrontier {
    int cx = 0;
    int cy = 0;
    int area = 0;
    int white = 0;
};

struct ExpectedPoint {
    int x = 0;
    int y = 0;
};

bool read_frontiers(std::istream& input, int count, std::vector<ExpectedFrontier>& out) {
    for (int i = 0; i < count; ++i) {
        std::string line;
        if (!std::getline(input, line)) {
            return false;
        }
        ExpectedFrontier frontier;
        if (std::sscanf(line.c_str(), "%d %d %d %d", &frontier.cx, &frontier.cy,
                        &frontier.area, &frontier.white) != 4) {
            return false;
        }
        out.push_back(frontier);
    }
    return true;
}

bool read_points(std::istream& input, int count, std::vector<ExpectedPoint>& out) {
    for (int i = 0; i < count; ++i) {
        std::string line;
        if (!std::getline(input, line)) {
            return false;
        }
        ExpectedPoint point;
        if (std::sscanf(line.c_str(), "%d %d", &point.x, &point.y) != 2) {
            return false;
        }
        out.push_back(point);
    }
    return true;
}

bool same_frontiers(const std::vector<frontier_core::FrontierCluster>& got,
                    const std::vector<ExpectedFrontier>& expected) {
    if (got.size() != expected.size()) {
        return false;
    }
    for (std::size_t i = 0; i < got.size(); ++i) {
        if (got[i].cx != expected[i].cx || got[i].cy != expected[i].cy ||
            got[i].area != expected[i].area || got[i].white_border != expected[i].white) {
            return false;
        }
    }
    return true;
}

std::vector<ExpectedPoint> sorted_copy(std::vector<frontier_core::GridPoint> points) {
    std::vector<ExpectedPoint> out;
    for (const auto& point : points) {
        out.push_back({point.x, point.y});
    }
    std::sort(out.begin(), out.end(), [](const ExpectedPoint& a, const ExpectedPoint& b) {
        if (a.x != b.x) {
            return a.x < b.x;
        }
        return a.y < b.y;
    });
    return out;
}

bool same_points(const std::vector<ExpectedPoint>& got, const std::vector<ExpectedPoint>& expected) {
    if (got.size() != expected.size()) {
        return false;
    }
    for (std::size_t i = 0; i < got.size(); ++i) {
        if (got[i].x != expected[i].x || got[i].y != expected[i].y) {
            return false;
        }
    }
    return true;
}

bool run_map_case(const std::string& name, std::istream& input) {
    std::string line;
    if (!std::getline(input, line)) {
        return false;
    }
    if (line == "INPUT" && !std::getline(input, line)) {
        return false;
    }
    int width = 0;
    int height = 0;
    int pad = 0;
    int inflation = 0;
    double resolution = 0;
    double origin_x = 0;
    double origin_y = 0;
    char frame_buffer[64];
    if (std::sscanf(line.c_str(), "%d %d %lf %lf %lf %d %d %63s", &width, &height, &resolution,
                    &origin_x, &origin_y, &pad, &inflation, frame_buffer) != 8) {
        std::cerr << name << " bad map header\n";
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int data_count = 0;
    if (std::sscanf(line.c_str(), "DATA %d", &data_count) != 1) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    std::vector<int8_t> data;
    {
        std::stringstream values(line);
        int value = 0;
        while (values >> value) {
            data.push_back(static_cast<int8_t>(value));
        }
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int has_robot = 0;
    double robot_x = 0;
    double robot_y = 0;
    if (std::sscanf(line.c_str(), "ROBOT %d %lf %lf", &has_robot, &robot_x, &robot_y) != 3) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    char method[32];
    int min_size = 0;
    int local_radius = 0;
    int regional = 0;
    int reset = 0;
    int max_reset = 0;
    int snap_radius = 0;
    if (std::sscanf(line.c_str(), "SELECT %31s %d %d %d %d %d %d", method, &min_size, &local_radius,
                    &regional, &reset, &max_reset, &snap_radius) != 7) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int has_last = 0;
    int last_x = 0;
    int last_y = 0;
    double last_wx = 0;
    double last_wy = 0;
    if (std::sscanf(line.c_str(), "LAST %d %d %d %lf %lf", &has_last, &last_x, &last_y, &last_wx,
                    &last_wy) != 5) {
        return false;
    }
    auto read_labeled_points = [&](const char* label, std::vector<frontier_core::GridPoint>& out) {
        if (!std::getline(input, line)) {
            return false;
        }
        int count = 0;
        std::string got;
        std::stringstream header(line);
        header >> got >> count;
        if (got != label) {
            return false;
        }
        for (int i = 0; i < count; ++i) {
            if (!std::getline(input, line)) {
                return false;
            }
            frontier_core::GridPoint point;
            if (std::sscanf(line.c_str(), "%d %d", &point.x, &point.y) != 2) {
                return false;
            }
            out.push_back(point);
        }
        return true;
    };
    std::vector<frontier_core::GridPoint> visited;
    std::vector<frontier_core::GridPoint> failed;
    if (!read_labeled_points("VISITED", visited) || !read_labeled_points("FAILED", failed)) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int has_cost = 0;
    frontier_core::CostmapInput cost;
    if (std::sscanf(line.c_str(), "COST %d", &has_cost) != 1) {
        return false;
    }
    if (has_cost) {
        char cost_frame[64];
        if (std::sscanf(line.c_str(), "COST %d %d %d %lf %lf %lf %lf %63s", &has_cost, &cost.width,
                        &cost.height, &cost.resolution, &cost.origin_x, &cost.origin_y, &cost.yaw,
                        cost_frame) != 8) {
            return false;
        }
        cost.frame = cost_frame;
        if (!std::getline(input, line)) {
            return false;
        }
        std::stringstream values(line);
        int value = 0;
        while (values >> value) {
            cost.data.push_back(static_cast<int8_t>(value));
        }
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int region_on = 0;
    char region_mode[32];
    double region_threshold = 0;
    int region_points = 0;
    if (std::sscanf(line.c_str(), "REGION %d %31s %lf %d", &region_on, region_mode,
                    &region_threshold, &region_points) != 4) {
        return false;
    }
    frontier_core::RegionInput region;
    region.enabled = region_on != 0;
    region.shape_mode = region_mode;
    region.close_threshold = region_threshold;
    for (int i = 0; i < region_points; ++i) {
        if (!std::getline(input, line)) {
            return false;
        }
        frontier_core::WorldPoint point;
        if (std::sscanf(line.c_str(), "%lf %lf", &point.x, &point.y) != 2) {
            return false;
        }
        region.points.push_back(point);
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int snap_count = 0;
    if (std::sscanf(line.c_str(), "SNAPS %d", &snap_count) != 1) {
        return false;
    }
    std::vector<frontier_core::GridPoint> snaps;
    for (int i = 0; i < snap_count; ++i) {
        if (!std::getline(input, line)) {
            return false;
        }
        frontier_core::GridPoint point;
        if (std::sscanf(line.c_str(), "%d %d", &point.x, &point.y) != 2) {
            return false;
        }
        snaps.push_back(point);
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int nomask = 0;
    if (std::sscanf(line.c_str(), "NOMASK %d", &nomask) != 1) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    frontier_core::MapInfo info;
    info.width = width;
    info.height = height;
    info.resolution = resolution;
    info.origin_x = origin_x;
    info.origin_y = origin_y;
    frontier_core::ClassifiedMap map;
    std::string error;
    const bool prepared = frontier_core::prepare_map(
        data.data(), data.size(), info, pad, inflation, frame_buffer, has_cost ? &cost : nullptr,
        region_on ? &region : nullptr, map, error);
    if (line.rfind("EXPECT error", 0) == 0 || line.rfind("EXPECT reject", 0) == 0) {
        expect(!prepared, name + " python rejects this input and C++ must reject it");
        expect(!std::getline(input, line) || line == "END", name + " END");
        return true;
    }
    expect(prepared, name + " prepare");
    if (!prepared) {
        std::cerr << name << " " << error << "\n";
        return false;
    }
    frontier_core::SelectInput select;
    select.method = method;
    select.min_frontier_size = min_size;
    select.local_radius = local_radius;
    select.regional_explore = regional != 0;
    select.frontier_reset_count = reset;
    select.max_frontier_resets = max_reset;
    select.snap_radius = snap_radius;
    select.has_robot = has_robot != 0;
    select.robot = {robot_x, robot_y};
    select.has_last_goal = has_last != 0;
    select.last_goal_grid = {last_x, last_y};
    select.last_goal_world = {last_wx, last_wy};
    select.visited = visited;
    select.failed = failed;
    const frontier_core::SelectResult result = frontier_core::select_goal(map, select);

    double ratio = 0;
    int geom_w = 0;
    int geom_h = 0;
    double geom_x = 0;
    double geom_y = 0;
    double geom_z = 0;
    int cost_used = 0;
    int mask_active = 0;
    int mask_inside = 0;
    auto need = [&](const std::string& prefix) {
        return line.rfind(prefix, 0) == 0;
    };
    if (!need("EXPECT ok") || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "RATIO %lf", &ratio) != 1 || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "GEOM %d %d %lf %lf %lf", &geom_w, &geom_h, &geom_x, &geom_y,
                    &geom_z) != 5 ||
        !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "COST_USED %d", &cost_used) != 1 || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "MASK %d %d", &mask_active, &mask_inside) != 2 ||
        !std::getline(input, line)) {
        return false;
    }
    int detected_count = 0;
    if (std::sscanf(line.c_str(), "DETECTED %d", &detected_count) != 1) {
        return false;
    }
    std::vector<ExpectedFrontier> detected;
    if (!read_frontiers(input, detected_count, detected) || !std::getline(input, line)) {
        return false;
    }
    int ordered_count = 0;
    if (std::sscanf(line.c_str(), "ORDERED %d", &ordered_count) != 1) {
        return false;
    }
    std::vector<ExpectedFrontier> ordered;
    if (!read_frontiers(input, ordered_count, ordered) || !std::getline(input, line)) {
        return false;
    }
    int has_goal = 0;
    int goal_x = 0;
    int goal_y = 0;
    double goal_wx = 0;
    double goal_wy = 0;
    if (std::sscanf(line.c_str(), "GOAL %d %d %d %lf %lf", &has_goal, &goal_x, &goal_y, &goal_wx,
                    &goal_wy) != 5 ||
        !std::getline(input, line)) {
        return false;
    }
    int out_reset = 0;
    if (std::sscanf(line.c_str(), "OUT_RESET %d", &out_reset) != 1 || !std::getline(input, line)) {
        return false;
    }
    int out_visited_count = 0;
    if (std::sscanf(line.c_str(), "OUT_VISITED %d", &out_visited_count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> out_visited;
    if (!read_points(input, out_visited_count, out_visited) || !std::getline(input, line)) {
        return false;
    }
    int out_failed_count = 0;
    if (std::sscanf(line.c_str(), "OUT_FAILED %d", &out_failed_count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> out_failed;
    if (!read_points(input, out_failed_count, out_failed) || !std::getline(input, line)) {
        return false;
    }
    int snap_out_count = 0;
    if (std::sscanf(line.c_str(), "SNAP_OUT %d", &snap_out_count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> snap_out;
    if (!read_points(input, snap_out_count, snap_out) || !std::getline(input, line)) {
        return false;
    }
    int nomask_count = 0;
    if (std::sscanf(line.c_str(), "NOMASK_OUT %d", &nomask_count) != 1) {
        return false;
    }
    std::vector<ExpectedFrontier> nomask_frontiers;
    if (!read_frontiers(input, nomask_count, nomask_frontiers)) {
        return false;
    }
    if (!std::getline(input, line) || line != "END") {
        return false;
    }

    expect(near(map.explored_ratio, ratio), name + " ratio");
    expect(map.info.width == geom_w && map.info.height == geom_h, name + " size");
    expect(near(map.info.origin_x, geom_x) && near(map.info.origin_y, geom_y), name + " origin");
    expect(map.costmap_used == (cost_used != 0), name + " costmap used");
    expect(map.region_active == (mask_active != 0) && map.region_inside == mask_inside,
           name + " region mask");
    expect(same_frontiers(result.detected, detected), name + " detected frontiers");
    expect(same_frontiers(result.ordered, ordered), name + " ordered frontiers");
    expect(result.has_goal == (has_goal != 0), name + " goal presence");
    if (has_goal && result.has_goal) {
        expect(result.goal.x == goal_x && result.goal.y == goal_y, name + " goal cell");
        expect(near(result.world.x, goal_wx) && near(result.world.y, goal_wy), name + " goal world");
    }
    expect(result.frontier_reset_count == out_reset, name + " reset count");
    expect(same_points(sorted_copy(result.visited), out_visited), name + " visited");
    expect(same_points(sorted_copy(result.failed), out_failed), name + " failed");
    expect(static_cast<int>(snaps.size()) == snap_out_count, name + " snap count");
    for (std::size_t i = 0; i < snaps.size() && i < snap_out.size(); ++i) {
        const frontier_core::GridPoint snapped =
            frontier_core::snap_to_free_cell(snaps[i].x, snaps[i].y, map, snap_radius);
        expect(snapped.x == snap_out[i].x && snapped.y == snap_out[i].y, name + " snap");
    }
    if (nomask) {
        const std::vector<frontier_core::FrontierCluster> raw = frontier_core::detect_frontiers(
            map.obstacle, map.explored, map.info.width, map.info.height, min_size, nullptr);
        expect(same_frontiers(raw, nomask_frontiers), name + " no-mask frontiers");
    }
    return true;
}

bool run_reproject_case(std::istream& input) {
    std::string line;
    if (!std::getline(input, line)) {
        return false;
    }
    frontier_core::ReprojectState state;
    double old_x = 0;
    double old_y = 0;
    double old_res = 0;
    if (std::sscanf(line.c_str(), "OLD %lf %lf %lf", &old_x, &old_y, &old_res) != 3) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    double new_x = 0;
    double new_y = 0;
    double new_res = 0;
    int new_w = 0;
    int new_h = 0;
    if (std::sscanf(line.c_str(), "NEW %lf %lf %lf %d %d", &new_x, &new_y, &new_res, &new_w,
                    &new_h) != 5) {
        return false;
    }
    auto read_grid = [&](const char* label, std::vector<frontier_core::GridPoint>& out) {
        if (!std::getline(input, line)) {
            return false;
        }
        int count = 0;
        char got[32];
        if (std::sscanf(line.c_str(), "%31s %d", got, &count) != 2 || std::string(got) != label) {
            return false;
        }
        for (int i = 0; i < count; ++i) {
            if (!std::getline(input, line)) {
                return false;
            }
            frontier_core::GridPoint point;
            if (std::sscanf(line.c_str(), "%d %d", &point.x, &point.y) != 2) {
                return false;
            }
            out.push_back(point);
        }
        return true;
    };
    if (!read_grid("VISITED", state.visited) || !read_grid("FAILED", state.failed) ||
        !read_grid("LOOP", state.loop_visited)) {
        return false;
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int hist_count = 0;
    if (std::sscanf(line.c_str(), "HIST %d", &hist_count) != 1) {
        return false;
    }
    for (int i = 0; i < hist_count; ++i) {
        if (!std::getline(input, line)) {
            return false;
        }
        frontier_core::HistoryPoint point;
        if (std::sscanf(line.c_str(), "%lf %lf %d %d", &point.wx, &point.wy, &point.gx,
                        &point.gy) != 4) {
            return false;
        }
        state.history.push_back(point);
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int has_world = 0;
    if (std::sscanf(line.c_str(), "LAST_WORLD %d %lf %lf", &has_world, &state.last_world.x,
                    &state.last_world.y) != 3) {
        return false;
    }
    state.has_last_world = has_world != 0;
    if (!std::getline(input, line)) {
        return false;
    }
    int has_grid = 0;
    if (std::sscanf(line.c_str(), "LAST_GRID %d %d %d", &has_grid, &state.last_grid.x,
                    &state.last_grid.y) != 3) {
        return false;
    }
    state.has_last_grid = has_grid != 0;
    expect(frontier_core::reproject_grid_state(old_x, old_y, old_res, new_x, new_y, new_res, new_w,
                                               new_h, state),
           "reproject runs");
    if (!std::getline(input, line) || line != "EXPECT ok" || !std::getline(input, line)) {
        return false;
    }
    int count = 0;
    if (std::sscanf(line.c_str(), "OUT_VISITED %d", &count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> expected_visited;
    if (!read_points(input, count, expected_visited) || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "OUT_FAILED %d", &count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> expected_failed;
    if (!read_points(input, count, expected_failed) || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "OUT_LOOP %d", &count) != 1) {
        return false;
    }
    std::vector<ExpectedPoint> expected_loop;
    if (!read_points(input, count, expected_loop) || !std::getline(input, line)) {
        return false;
    }
    if (std::sscanf(line.c_str(), "OUT_HIST %d", &count) != 1) {
        return false;
    }
    std::vector<frontier_core::HistoryPoint> expected_hist;
    for (int i = 0; i < count; ++i) {
        if (!std::getline(input, line)) {
            return false;
        }
        frontier_core::HistoryPoint point;
        if (std::sscanf(line.c_str(), "%lf %lf %d %d", &point.wx, &point.wy, &point.gx,
                        &point.gy) != 4) {
            return false;
        }
        expected_hist.push_back(point);
    }
    if (!std::getline(input, line)) {
        return false;
    }
    int has_last = 0;
    int last_x = 0;
    int last_y = 0;
    if (std::sscanf(line.c_str(), "OUT_LAST %d %d %d", &has_last, &last_x, &last_y) != 3) {
        return false;
    }
    if (!std::getline(input, line) || line != "END") {
        return false;
    }
    expect(same_points(sorted_copy(state.visited), expected_visited), "reproject visited");
    expect(same_points(sorted_copy(state.failed), expected_failed), "reproject failed");
    expect(same_points(sorted_copy(state.loop_visited), expected_loop), "reproject loop");
    expect(state.history.size() == expected_hist.size(), "reproject history count");
    for (std::size_t i = 0; i < state.history.size() && i < expected_hist.size(); ++i) {
        expect(state.history[i].gx == expected_hist[i].gx &&
                   state.history[i].gy == expected_hist[i].gy &&
                   near(state.history[i].wx, expected_hist[i].wx) &&
                   near(state.history[i].wy, expected_hist[i].wy),
               "reproject history point");
    }
    expect(state.has_last_grid == (has_last != 0), "reproject last presence");
    if (has_last) {
        expect(state.last_grid.x == last_x && state.last_grid.y == last_y, "reproject last grid");
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: frontier_core_test baseline.txt\n";
        return 2;
    }
    std::ifstream input(argv[1]);
    if (!input) {
        std::cerr << "cannot open " << argv[1] << "\n";
        return 2;
    }
    std::string line;
    int cases = 0;
    while (std::getline(input, line)) {
        if (line.empty()) {
            continue;
        }
        char name[128];
        char kind[32];
        if (std::sscanf(line.c_str(), "CASE %127s %31s", name, kind) != 2) {
            std::cerr << "bad case line " << line << "\n";
            return 2;
        }
        ++cases;
        const bool ok = std::string(kind) == "reproject" ? run_reproject_case(input)
                                                         : run_map_case(name, input);
        if (!ok) {
            std::cerr << "CASE_PARSE " << name << "\n";
            return 2;
        }
    }
    if (g_fails != 0) {
        std::cerr << "FRONTIER_CORE_FAIL cases=" << cases << " checks=" << g_checks
                  << " fails=" << g_fails << "\n";
        return 1;
    }
    std::cout << "FRONTIER_CORE_PASS cases=" << cases << " checks=" << g_checks << "\n";
    return 0;
}
