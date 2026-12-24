#include "marl_mapping/exploration_logic.hpp"

#include <algorithm>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

int g_checks = 0;
int g_failures = 0;
std::string g_scenario = "setup";

void fail(const std::string& message) {
    std::cerr << "FAIL " << g_scenario << ": " << message << "\n";
    g_failures += 1;
}

void check(bool ok, const std::string& message) {
    g_checks += 1;
    if (!ok) fail(message);
}

bool near(double left, double right) {
    return std::fabs(left - right) <= 1e-9;
}

std::vector<std::string> tokens(const std::string& line) {
    std::istringstream stream(line);
    std::vector<std::string> out;
    std::string token;
    while (stream >> token) out.push_back(token);
    return out;
}

struct Reader {
    std::ifstream in;
    std::string line;

    bool next(std::vector<std::string>& out) {
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            out = tokens(line);
            if (!out.empty()) return true;
        }
        return false;
    }

    bool raw(std::string& out) {
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            out = line;
            return true;
        }
        return false;
    }
};

struct Point {
    int x;
    int y;
    bool operator<(const Point& other) const {
        if (x != other.x) return x < other.x;
        return y < other.y;
    }
    bool operator==(const Point& other) const { return x == other.x && y == other.y; }
};

std::vector<Point> sorted_points(const std::vector<frontier_core::GridPoint>& points) {
    std::vector<Point> out;
    for (const auto& point : points) out.push_back(Point{point.x, point.y});
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<Point> read_points(Reader& reader, const std::string& label) {
    std::vector<std::string> line;
    if (!reader.next(line) || line.size() != 2 || line[0] != label) {
        fail("expected " + label);
        return {};
    }
    const int count = std::stoi(line[1]);
    std::vector<Point> points;
    for (int i = 0; i < count; ++i) {
        if (!reader.next(line) || line.size() != 2) {
            fail(label + " point");
            return points;
        }
        points.push_back(Point{std::stoi(line[0]), std::stoi(line[1])});
    }
    return points;
}

void expect_snap(Reader& reader, exploration_logic::ExplorationLogic& logic) {
    std::vector<std::string> line;
    if (!reader.next(line) || line.size() != 16 || line[0] != "SNAP") {
        fail("missing SNAP");
        return;
    }
    const std::vector<std::string> snap = line;
    check(logic.exploring() == (snap[1] == "1"), "exploring");
    check(logic.step_count() == std::stoi(snap[2]), "step");
    check(logic.stored_state() == snap[3], "stored " + logic.stored_state() + " != " + snap[3]);
    check(logic.derived_state() == snap[4], "derived " + logic.derived_state() + " != " + snap[4]);
    const bool has_goal = snap[5] == "1";
    check(logic.has_goal() == has_goal, "has_goal");
    if (snap[6] == "-1") {
        check(!logic.has_last_grid(), "last grid");
    } else {
        check(logic.has_last_grid(), "missing last grid");
        check(logic.last_grid().x == std::stoi(snap[6]) &&
                  logic.last_grid().y == std::stoi(snap[7]),
              "last grid value");
    }
    if (has_goal) {
        check(near(logic.goal_world().x, std::stod(snap[8])) &&
                  near(logic.goal_world().y, std::stod(snap[9])),
              "goal world");
    }
    const int sent = std::stoi(snap[10]);
    const int cancels = std::stoi(snap[11]);
    const int saves = std::stoi(snap[12]);
    check(logic.loop_closure_phase() == (std::stoi(snap[13]) == 1), "loop phase");
    check(logic.loop_closure_count() == std::stoi(snap[14]), "loop count");
    check(logic.frontier_reset_count() == std::stoi(snap[15]), "reset count");
    int got_sent = 0;
    int got_cancel = 0;
    int got_save = 0;
    int got_finish = 0;
    std::vector<std::string> texts;
    bool cancel_before_progress = false;
    bool progress_before_save = true;
    bool seen_progress = false;
    for (const auto& action : logic.actions()) {
        if (action.kind == exploration_logic::ActionKind::PublishGoal) {
            got_sent += 1;
            check(near(action.orientation_w, 1.0), "goal w");
            check(action.text == logic.params().map_frame, "goal frame");
            if (has_goal) {
                check(near(action.world.x, logic.goal_world().x) &&
                          near(action.world.y, logic.goal_world().y),
                      "published world");
            }
        } else if (action.kind == exploration_logic::ActionKind::CancelGoal) {
            got_cancel += 1;
            if (!seen_progress) cancel_before_progress = true;
        } else if (action.kind == exploration_logic::ActionKind::SaveMap) {
            got_save += 1;
            if (!seen_progress) progress_before_save = false;
        } else if (action.kind == exploration_logic::ActionKind::PublishProgress) {
            texts.push_back(action.text);
            seen_progress = true;
        } else if (action.kind == exploration_logic::ActionKind::Finish) {
            got_finish += 1;
            check(action.text == logic.stored_state(), "finish state");
        }
    }
    check(got_sent == sent, "sent goals");
    check(got_cancel == cancels, "cancels");
    check(got_save == saves, "saves");
    if (cancels > 0 && !texts.empty()) {
        check(cancel_before_progress, "cancel before progress");
        check(progress_before_save, "progress before save");
        check(got_finish == 1, "finish action");
    }
    if (cancels > 0 && texts.empty()) check(got_finish == 0, "shutdown finish");

    if (!reader.next(line) || line.size() != 2 || line[0] != "TEXTS") {
        fail("missing TEXTS");
        return;
    }
    const int text_count = std::stoi(line[1]);
    std::vector<std::string> expected_texts;
    for (int i = 0; i < text_count; ++i) {
        std::string text;
        if (!reader.raw(text)) {
            fail("missing progress text");
            return;
        }
        expected_texts.push_back(text);
    }
    check(texts.size() == expected_texts.size(), "progress count");
    for (std::size_t i = 0; i < texts.size() && i < expected_texts.size(); ++i) {
        check(texts[i] == expected_texts[i], "progress\n cpp: " + texts[i] +
                                                 "\n py:  " + expected_texts[i]);
    }

    const auto failed = read_points(reader, "FAILED");
    const auto visited = read_points(reader, "VISITED");
    check(sorted_points(logic.failed()) == failed, "failed points");
    check(sorted_points(logic.visited()) == visited, "visited points");

    if (!reader.next(line) || line.size() != 2 || line[0] != "HISTORY") {
        fail("missing HISTORY");
        return;
    }
    const int history_count = std::stoi(line[1]);
    check(static_cast<int>(logic.history().size()) == history_count, "history size");
    for (int i = 0; i < history_count; ++i) {
        if (!reader.next(line) || line.size() != 4) {
            fail("history point");
            return;
        }
        if (i < static_cast<int>(logic.history().size())) {
            const auto& item = logic.history()[static_cast<std::size_t>(i)];
            check(item.gx == std::stoi(line[0]) && item.gy == std::stoi(line[1]),
                  "history grid");
            check(near(item.wx, std::stod(line[2])) && near(item.wy, std::stod(line[3])),
                  "history world");
        }
    }
    const auto loop_now = read_points(reader, "LOOPNOW");
    check(sorted_points(logic.loop_visited_now()) == loop_now, "loop visited");
}

void apply_param(exploration_logic::ExplorationLogic& logic, const std::string& name,
                 const std::string& value) {
    auto& params = logic.params();
    if (name == "max_steps") params.max_steps = std::stoi(value);
    else if (name == "enable_loop_closure") params.enable_loop_closure = std::stoi(value) != 0;
    else if (name == "save_data") params.save_data = std::stoi(value) != 0;
    else if (name == "loop_min_distance") params.loop_closure_min_distance = std::stod(value);
    else if (name == "max_revisits") params.loop_closure_max_revisits = std::stoi(value);
    else if (name == "plan_watch") params.plan_watch_enabled = std::stoi(value) != 0;
    else if (name == "trigger_delay") params.loop_closure_trigger_delay = std::stod(value);
    else if (name == "max_stuck") params.max_stuck_duration = std::stod(value);
    else if (name == "progress_enabled") params.progress_enabled = std::stoi(value) != 0;
    else fail("unknown param " + name);
}

struct PendingRegion {
    bool enabled = false;
    std::string mode = "convex_hull";
    double threshold = 2.0;
    std::vector<frontier_core::WorldPoint> points;
};

void apply_map(Reader& reader, exploration_logic::ExplorationLogic& logic,
               const PendingRegion& region, const std::vector<std::string>& map_line) {
    frontier_core::MapInfo info;
    info.width = std::stoi(map_line[1]);
    info.height = std::stoi(map_line[2]);
    info.resolution = std::stod(map_line[3]);
    info.origin_x = std::stod(map_line[4]);
    info.origin_y = std::stod(map_line[5]);
    const int pad = std::stoi(map_line[6]);
    const int inflation = std::stoi(map_line[7]);
    std::vector<std::string> data_line;
    if (!reader.next(data_line) || data_line.empty() || data_line[0] != "DATA") {
        fail("missing DATA");
        return;
    }
    const int count = info.width * info.height;
    if (static_cast<int>(data_line.size()) != count + 1) {
        fail("DATA length");
        return;
    }
    std::vector<int8_t> data(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) data[static_cast<std::size_t>(i)] = static_cast<int8_t>(std::stoi(data_line[static_cast<std::size_t>(i + 1)]));
    frontier_core::RegionInput region_input;
    region_input.enabled = region.enabled;
    region_input.shape_mode = region.mode;
    region_input.close_threshold = region.threshold;
    region_input.points = region.points;
    frontier_core::ClassifiedMap map;
    std::string error;
    const bool ok = frontier_core::prepare_map(
        data.data(), data.size(), info, pad, inflation, logic.params().map_frame, nullptr,
        region.enabled ? &region_input : nullptr, map, error);
    check(ok, "prepare_map " + error);
    if (ok) logic.set_map(map);
}

void replay(const std::string& path) {
    Reader reader;
    reader.in.open(path);
    if (!reader.in) {
        fail("cannot open " + path);
        return;
    }
    exploration_logic::ExplorationLogic logic;
    PendingRegion region;
    std::vector<std::string> line;
    int scenarios = 0;
    while (reader.next(line)) {
        const std::string& command = line[0];
        if (command == "SCENARIO") {
            g_scenario = line.size() > 1 ? line[1] : "unnamed";
            logic = exploration_logic::ExplorationLogic();
            region = PendingRegion();
            scenarios += 1;
            continue;
        }
        if (command == "PARAM") {
            apply_param(logic, line[1], line[2]);
            continue;
        }
        if (command == "REGION") {
            region.enabled = std::stoi(line[1]) != 0;
            region.mode = line[2];
            region.threshold = std::stod(line[3]);
            const int count = std::stoi(line[4]);
            region.points.clear();
            logic.params().enable_region_filter = region.enabled;
            logic.params().region_shape_mode = region.mode;
            for (int i = 0; i < count; ++i) {
                std::vector<std::string> point;
                if (!reader.next(point) || point.size() != 2) {
                    fail("region point");
                    return;
                }
                region.points.push_back(
                    frontier_core::WorldPoint{std::stod(point[0]), std::stod(point[1])});
            }
            continue;
        }
        if (command == "MAP") {
            apply_map(reader, logic, region, line);
            continue;
        }
        if (command == "POSE") {
            logic.set_pose(line[1] == "1",
                           frontier_core::WorldPoint{std::stod(line[2]), std::stod(line[3])});
            continue;
        }
        if (command == "POSE_OFF") {
            check(logic.has_goal(), "POSE_OFF");
            logic.set_pose(true, frontier_core::WorldPoint{
                                     logic.goal_world().x + std::stod(line[1]),
                                     logic.goal_world().y + std::stod(line[2])});
            continue;
        }
        if (command == "SET_RESET") {
            logic.set_frontier_reset_count(std::stoi(line[1]));
            continue;
        }
        logic.clear_actions();
        if (command == "START") logic.start(std::stod(line[1]));
        else if (command == "TICK") logic.tick(std::stod(line[1]));
        else if (command == "PLAN") logic.on_plan(std::stoi(line[1]));
        else if (command == "PROGRESS") logic.on_progress_timer(std::stod(line[1]));
        else if (command == "SHUTDOWN") logic.shutdown();
        else {
            fail("unknown command " + command);
            return;
        }
        expect_snap(reader, logic);
        if (g_failures > 30) return;
    }
    check(scenarios > 0, "no scenarios");
    std::cout << "SCENARIOS " << scenarios << "\n";
}

void check_map_wait_and_missing_map() {
    g_scenario = "map_wait_source";
    exploration_logic::ExplorationLogic logic;
    logic.begin_map_wait(10.0);
    check(logic.stored_state() == "WAITING_MAP", "waiting map state");
    check(!logic.actions().empty() &&
              logic.actions().back().kind == exploration_logic::ActionKind::PublishProgress &&
              logic.actions().back().text.find("state=WAITING_MAP") != std::string::npos,
          "waiting map progress");
    check(!logic.map_wait_should_start(70.0), "exactly 60s still waits");
    check(logic.map_wait_should_start(70.5), "past 60s starts");

    frontier_core::ClassifiedMap unknown;
    unknown.explored = {0, 0, 0};
    logic.set_map(unknown);
    check(!logic.map_wait_should_start(10.0), "unknown map keeps waiting");
    frontier_core::ClassifiedMap known;
    known.explored = {0, 1};
    logic.set_map(known);
    check(logic.map_wait_should_start(10.0), "known cell ends the wait");

    g_scenario = "missing_map_safety";
    exploration_logic::ExplorationLogic bare;
    bare.start(0.0);
    bare.clear_actions();
    bare.tick(3.0);
    check(bare.exploring(), "missing map stays active");
    check(!bare.has_goal(), "missing map publishes nothing");
    check(bare.stored_state() == "SELECTING_GOAL", "missing map does not stop");
    check(!bare.actions().empty() && bare.actions().front().text == "no_map", "no_map wait");
    bare.clear_actions();
    bare.tick(100.0);
    check(bare.exploring() && bare.stored_state() == "SELECTING_GOAL",
          "missing map must not use the no-frontier timeout");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: exploration_logic_test TRACE\n";
        return 2;
    }
    replay(argv[1]);
    check_map_wait_and_missing_map();
    if (g_failures == 0) {
        std::cout << "EXPLORATION_LOGIC_PASS checks=" << g_checks << "\n";
        return 0;
    }
    std::cout << "EXPLORATION_LOGIC_FAIL checks=" << g_checks
              << " failures=" << g_failures << "\n";
    return 1;
}
