#include "status_logic.hpp"

#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <string>

namespace {

int failures = 0;
int checks = 0;

void expect(bool condition, const std::string& name) {
    ++checks;
    if (!condition) {
        std::cerr << "FAIL " << name << "\n";
        ++failures;
    } else {
        std::cout << "PASS " << name << "\n";
    }
}

void expect_eq(const std::string& name, const std::string& got, const std::string& want) {
    ++checks;
    if (got != want) {
        std::cerr << "FAIL " << name << " got='" << got << "' want='" << want << "'\n";
        ++failures;
    } else {
        std::cout << "PASS " << name << "\n";
    }
}

status_state::MapGrid grid(int width, int height, double resolution, int fill) {
    status_state::MapGrid map;
    map.frame_id = "map";
    map.resolution = resolution;
    map.width = width;
    map.height = height;
    map.x0 = 0.0;
    map.y0 = 0.0;
    map.data.assign(static_cast<std::size_t>(width * height), static_cast<int8_t>(fill));
    return map;
}

void set_cell(status_state::MapGrid& map, int col, int row, int value) {
    map.data[static_cast<std::size_t>(row * map.width + col)] = static_cast<int8_t>(value);
}

std::optional<std::vector<int>> no_service() { return std::nullopt; }

std::string write_config(const std::string& name, const std::string& body) {
    const std::string path = "/tmp/" + name;
    std::ofstream output(path);
    output << body;
    return path;
}

void test_localization() {
    status_state::StatusCore core;
    expect_eq("no_score_yet", core.derive_localization(0.0), "LOCALIZED LOW");

    core.on_score(0.7, 10.0);
    expect_eq("score_equal_0.7", core.derive_localization(10.0), "LOCALIZED HIGH");
    core.on_score(std::nextafter(0.7, 0.0), 10.0);
    expect_eq("score_below_0.7", core.derive_localization(10.0), "LOCALIZED LOW");
    core.on_score(0.3, 10.0);
    expect_eq("score_equal_0.3", core.derive_localization(10.0), "LOCALIZED LOW");
    core.on_score(std::nextafter(0.3, 0.0), 10.0);
    expect_eq("score_below_0.3", core.derive_localization(10.0), "LOST");
    core.on_score(1.0, 10.0);
    expect_eq("age_equal_5_keeps_score", core.derive_localization(15.0), "LOCALIZED HIGH");
    expect_eq("age_above_5_lost",
              core.derive_localization(std::nextafter(15.0, 100.0)), "LOST");
    core.on_score(std::numeric_limits<double>::quiet_NaN(), 20.0);
    expect_eq("nan_score_lost", core.derive_localization(20.0), "LOST");

    core.set_localization_override("LOST");
    core.on_score(1.0, 20.0);
    expect_eq("loc_override", core.derive_localization(30.0), "LOST");
}

void test_mapping() {
    status_state::StatusCore core;
    int calls = 0;
    auto counting = [&]() {
        ++calls;
        return std::optional<std::vector<int>>{std::vector<int>{1}};
    };
    expect_eq("no_data_lost", core.derive_mapping(no_service), "LOST");

    core.on_score(0.1, 1.0);
    expect_eq("score_without_service_initializing", core.derive_mapping(no_service), "INITIALIZING");
    expect_eq("empty_states_initializing",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{}}; }),
              "INITIALIZING");
    expect_eq("deleted_only_initializing",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{3, 3}}; }),
              "INITIALIZING");
    expect_eq("finished_with_score_localization",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{1}}; }),
              "LOCALIZATION ON");
    expect_eq("frozen_with_score_localization",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{2}}; }),
              "LOCALIZATION ON");
    expect_eq("active_wins",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{1, 0, 2}}; }),
              "MAPPING ON");

    status_state::StatusCore no_score;
    expect_eq("finished_without_score_initializing",
              no_score.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{1}}; }),
              "INITIALIZING");
    expect_eq("service_down_without_score_lost", no_score.derive_mapping(no_service), "LOST");

    core.on_map_control("saved");
    expect_eq("saved_falls_through_to_finished",
              core.derive_mapping([] { return std::optional<std::vector<int>>{std::vector<int>{1}}; }),
              "LOCALIZATION ON");
    core.on_map_control("Please START now");
    calls = 0;
    expect_eq("start_substring", core.derive_mapping(counting), "MAPPING ON");
    expect(calls == 0, "start_skips_service");
    core.on_map_control("restart");
    expect_eq("restart_contains_start", core.derive_mapping(counting), "MAPPING ON");

    core.set_mapping_override("LOST");
    calls = 0;
    expect_eq("map_override", core.derive_mapping(counting), "LOST");
    expect(calls == 0, "override_skips_service");
}

void test_navigation() {
    status_state::StatusCore core;
    expect_eq("nav_idle_init", core.derive_navigation(0.0), "IDLE");
    expect(!status_state::velocity_is_active(0.001, 0.0, 0.0), "speed_equal_0.001_inactive");
    expect(status_state::velocity_is_active(std::nextafter(0.001, 1.0), 0.0, 0.0),
           "speed_above_0.001_active");
    expect(!status_state::velocity_is_active(0.0, 0.0, 0.0), "linear_z_not_in_formula");
    expect(!status_state::velocity_is_active(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
           "nan_speed_inactive");

    core.on_twist(0.001, 0.0, 0.0, 5.0);
    expect_eq("exact_threshold_does_not_stamp", core.derive_navigation(5.0), "IDLE");
    core.on_twist(0.0, 0.0, 0.002, 5.0);
    expect_eq("fresh_cmd", core.derive_navigation(5.0), "NAVIGATING");
    expect_eq("age_equal_2_still_navigating", core.derive_navigation(7.0), "NAVIGATING");
    expect_eq("age_above_2_idle",
              core.derive_navigation(std::nextafter(7.0, 100.0)), "IDLE");

    core.on_goal_status(1);
    expect_eq("goal_1", core.derive_navigation(100.0), "NAVIGATING");
    core.on_goal_status(3);
    expect_eq("goal_3", core.derive_navigation(100.0), "ARRIVED");
    core.on_goal_status(4);
    expect_eq("goal_4", core.derive_navigation(100.0), "FAILED");
    core.on_goal_status(5);
    expect_eq("goal_5", core.derive_navigation(100.0), "CANCELLED");
    core.on_goal_status(std::nullopt);
    expect_eq("empty_goal_keeps_last", core.derive_navigation(100.0), "CANCELLED");
    core.on_goal_status(2);
    core.on_twist(0.01, 0.0, 0.0, 50.0);
    expect_eq("other_goal_falls_through_to_cmd", core.derive_navigation(50.0), "NAVIGATING");
    core.on_goal_status(1);
    expect_eq("goal_beats_fresh_cmd", core.derive_navigation(50.0), "NAVIGATING");
    core.on_goal_status(3);
    expect_eq("arrived_beats_fresh_cmd", core.derive_navigation(50.0), "ARRIVED");

    core.set_navigation_override("FAILED");
    expect_eq("nav_override", core.derive_navigation(0.0), "FAILED");
}

std::function<bool(double&, double&)> at(double x, double y) {
    return [x, y](double& ox, double& oy) {
        ox = x;
        oy = y;
        return true;
    };
}

void test_boundary() {
    status_state::StatusCore core;
    bool looked = false;
    auto lookup = [&](double& x, double& y) {
        looked = true;
        x = 5.0;
        y = 5.0;
        return true;
    };
    expect(!core.step_boundary(0.0, lookup).has_value(), "no_map_no_publish");
    expect(!looked, "no_map_skips_tf");

    auto map = grid(10, 10, 1.0, 0);
    expect(core.on_map(map, 10.0), "first_map_is_switch");
    looked = false;
    expect(!core.step_boundary(12.9, lookup).has_value(), "settle_before_3s");
    expect(!looked, "settle_skips_tf");
    auto at_deadline = core.step_boundary(13.0, at(5.0, 5.0));
    expect(at_deadline.has_value(), "settle_equal_3s_publishes");
    expect_eq("center_inside", *at_deadline, "INSIDE_MAP");
    expect_eq("distance_equal_0.5_from_inside", *core.step_boundary(14.0, at(0.5, 5.0)), "INSIDE_MAP");
    expect_eq("distance_below_0.5", *core.step_boundary(14.0, at(0.4, 5.0)), "NEAR_BOUNDARY");
    expect_eq("distance_equal_0.5_stays_near", *core.step_boundary(14.0, at(0.5, 5.0)), "NEAR_BOUNDARY");
    expect_eq("hysteresis_holds", *core.step_boundary(14.0, at(0.59, 5.0)), "NEAR_BOUNDARY");
    expect_eq("hysteresis_equal_0.6_exits", *core.step_boundary(14.0, at(0.6, 5.0)), "INSIDE_MAP");
    expect_eq("no_reenter_from_inside", *core.step_boundary(14.0, at(0.59, 5.0)), "INSIDE_MAP");

    expect_eq("outside_rect", *core.step_boundary(14.0, at(-1.0, 5.0)), "OUT_OF_MAP");
    expect_eq("right_edge_cell_missing", *core.step_boundary(14.0, at(10.0, 5.0)), "OUT_OF_MAP");

    set_cell(map, 1, 1, 90);
    status_state::StatusCore walls;
    walls.on_map(map, 0.0);
    expect_eq("occupancy_90", *walls.step_boundary(3.0, at(1.5, 1.5)), "OUT_OF_MAP");
    set_cell(map, 1, 1, 89);
    walls.on_map(map, 10.0);
    expect_eq("occupancy_89", *walls.step_boundary(13.0, at(1.5, 1.5)), "INSIDE_MAP");
    set_cell(map, 5, 5, -1);
    walls.on_map(map, 20.0);
    expect_eq("unknown_cell", *walls.step_boundary(23.0, at(5.5, 5.5)), "OUT_OF_MAP");

    status_state::StatusConfig keep_unknown;
    keep_unknown.treat_unknown_as_oob = false;
    status_state::StatusCore unknown_ok(keep_unknown);
    unknown_ok.on_map(map, 0.0);
    expect_eq("unknown_allowed", *unknown_ok.step_boundary(3.0, at(5.5, 5.5)), "INSIDE_MAP");

    status_state::MapGrid hole = grid(4, 4, 1.0, -1);
    set_cell(hole, 1, 1, 0);
    set_cell(hole, 2, 1, 0);
    set_cell(hole, 1, 2, 0);
    set_cell(hole, 2, 2, 0);
    status_state::StatusCore tight;
    tight.on_map(hole, 0.0);
    expect_eq("outside_tight_bbox", *tight.step_boundary(3.0, at(0.5, 0.5)), "OUT_OF_MAP");
    expect_eq("inside_tight_near", *tight.step_boundary(3.0, at(1.2, 1.2)), "NEAR_BOUNDARY");

    bool tf_failed_lookup = false;
    status_state::StatusCore tf_fail;
    tf_fail.on_map(grid(10, 10, 1.0, 0), 0.0);
    auto failed = tf_fail.step_boundary(3.0, [](double&, double&) { return false; });
    expect(!failed.has_value(), "tf_failure_no_publish");
    expect_eq("tf_failure_then_near", *tf_fail.step_boundary(3.1, at(0.2, 5.0)), "NEAR_BOUNDARY");
    failed = tf_fail.step_boundary(3.2, [&](double&, double&) {
        tf_failed_lookup = true;
        return false;
    });
    expect(!failed.has_value() && tf_failed_lookup, "later_tf_failure_no_publish");
    expect_eq("hysteresis_survives_tf_failure",
              *tf_fail.step_boundary(3.3, at(0.55, 5.0)), "NEAR_BOUNDARY");

    status_state::StatusCore switched;
    auto base = grid(10, 10, 1.0, 0);
    switched.on_map(base, 0.0);
    expect_eq("before_switch_near", *switched.step_boundary(3.0, at(0.2, 5.0)), "NEAR_BOUNDARY");
    expect(!switched.on_map(base, 4.0), "same_signature_is_not_switch");
    expect_eq("same_map_keeps_hysteresis",
              *switched.step_boundary(4.1, at(0.55, 5.0)), "NEAR_BOUNDARY");
    base.x0 = 1.0;
    expect(switched.on_map(base, 5.0), "origin_change_is_switch");
    expect(!switched.step_boundary(7.9, at(0.55, 5.0)).has_value(), "switch_suppresses_3s");
    expect_eq("switch_clears_hysteresis",
              *switched.step_boundary(8.0, at(1.55, 5.0)), "INSIDE_MAP");
}

void test_overrides() {
    const auto path = write_config(
        "status_state_logic_config.json",
        "{\"localization\":\"LOST\",\"mapping\":\"INITIALIZING\",\"nav\":\"ARRIVED\"}\n");
    status_state::OverrideSource ros_wins;
    ros_wins.has_ros = true;
    ros_wins.ros_text = "LOCALIZED HIGH";
    ros_wins.has_env = true;
    ros_wins.env_text = "LOST";
    ros_wins.config_path = path;
    auto ros = status_state::resolve_override("localization", status_state::valid_localization(), ros_wins);
    expect(ros.value && *ros.value == "LOCALIZED HIGH", "ros_beats_env_and_config");

    status_state::OverrideSource env_wins;
    env_wins.has_ros = true;
    env_wins.ros_text = "auto";
    env_wins.has_env = true;
    env_wins.env_text = "MAPPING ON";
    env_wins.config_path = path;
    auto env = status_state::resolve_override("mapping", status_state::valid_mapping(), env_wins);
    expect(env.value && *env.value == "MAPPING ON", "invalid_ros_falls_through_to_env");
    expect(!env.warnings.empty(), "invalid_ros_warns");

    status_state::OverrideSource config_wins;
    config_wins.has_env = true;
    config_wins.env_text = "nope";
    config_wins.config_path = path;
    auto cfg = status_state::resolve_override("nav", status_state::valid_navigation(), config_wins);
    expect(cfg.value && *cfg.value == "ARRIVED", "invalid_env_falls_through_to_config");

    status_state::OverrideSource bad_value;
    bad_value.config_path = write_config("status_state_logic_bad.json", "{\"nav\":\"NOPE\"}\n");
    auto bad = status_state::resolve_override("nav", status_state::valid_navigation(), bad_value);
    expect(!bad.value.has_value(), "invalid_config_has_no_override");

    status_state::OverrideSource missing;
    missing.config_path = "/tmp/status_state_logic_missing.json";
    auto gone = status_state::resolve_override("nav", status_state::valid_navigation(), missing);
    expect(!gone.value.has_value() && !gone.warnings.empty(), "missing_config_has_no_override");

    status_state::OverrideSource broken;
    broken.config_path = write_config("status_state_logic_broken.json", "{");
    auto junk = status_state::resolve_override("nav", status_state::valid_navigation(), broken);
    expect(!junk.value.has_value(), "bad_json_has_no_override");

    status_state::OverrideSource none;
    auto empty = status_state::resolve_override("localization", status_state::valid_localization(), none);
    expect(!empty.value.has_value() && empty.warnings.empty(), "unset_sources_have_no_override");

    expect(status_state::clamp_rate_hz(1.0) == 1.0, "default_rate");
    expect(status_state::clamp_rate_hz(0.1) == 0.1, "min_rate");
    expect(status_state::clamp_rate_hz(0.0) == 0.1, "rate_floor");
}

}  // namespace

int main() {
    test_localization();
    test_mapping();
    test_navigation();
    test_boundary();
    test_overrides();
    if (failures != 0) {
        std::cerr << "LOGIC_FAIL checks=" << checks << " failures=" << failures << "\n";
        return 1;
    }
    std::cout << "LOGIC_PASS checks=" << checks << "\n";
    return 0;
}
