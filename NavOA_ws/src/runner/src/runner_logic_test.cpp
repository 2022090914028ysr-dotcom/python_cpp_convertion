#include "runner_logic.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

int g_checks = 0;
int g_fails = 0;

void expect(bool ok, const char* text, int line) {
    ++g_checks;
    if (!ok) {
        ++g_fails;
        std::cerr << "FAIL " << line << ": " << text << "\n";
    }
}

void expect_eq(const std::string& got, const std::string& want, int line) {
    ++g_checks;
    if (got != want) {
        ++g_fails;
        std::cerr << "FAIL " << line << "\n got  " << got << "\n want " << want << "\n";
    }
}

#define EXPECT(cond) expect(static_cast<bool>(cond), #cond, __LINE__)
#define EXPECT_EQ(got, want) expect_eq((got), (want), __LINE__)

// CartographerApi mock. The subprocess-based runner only exercises write_state
// (save) and read_states (status); finish/start remain for interface parity.
class FakeCarto : public runner::CartographerApi {
public:
    bool up = true;
    bool write_ok = true;
    std::vector<runner::TrajectoryPoint> states;
    std::vector<std::string> writes;

    bool ready(const std::string&) override { return up; }

    bool read_states(std::vector<runner::TrajectoryPoint>& out) override {
        out = states;
        return true;
    }

    bool finish(int) override { return true; }

    bool start(const runner::StartRequest&, int& id) override {
        id = 7;
        return true;
    }

    bool write_state(const std::string& filename) override {
        writes.push_back(filename);
        return write_ok;
    }
};

// CartographerControl mock: records mapping/localization starts and stops.
class FakeCartographer : public runner::CartographerControl {
public:
    bool mapping_ok = true;
    bool localization_ok = true;
    bool is_running = false;
    std::vector<std::string> started;
    std::vector<runner::MapPaths> maps;

    bool start_mapping() override {
        if (!mapping_ok) {
            return false;
        }
        is_running = true;
        started.push_back("mapping");
        return true;
    }

    bool start_localization(const runner::MapPaths& map) override {
        if (!localization_ok) {
            return false;
        }
        is_running = true;
        maps.push_back(map);
        started.push_back("localization:" + map.pbstream);
        return true;
    }

    void stop() override { is_running = false; }
    bool running() const override { return is_running; }
};

struct World {
    FakeCarto carto;
    FakeCartographer cartographer;
    runner::RecordingExploration explore;
    runner::RecordingShutdown shutdown;
    std::vector<std::string> maps;
    bool have_resolved_map = false;
    runner::MapPaths resolved_map;
    std::vector<std::string> nav_map_stems;
    int cancel_nav_count = 0;
    double clock = 10.0;
    runner::RunnerCore core;

    World()
        : core(make_config(),
               carto,
               cartographer,
               explore,
               shutdown,
               [this]() { return maps; },
               [this](const std::string&) -> std::optional<runner::MapPaths> {
                   if (!have_resolved_map) {
                       return std::nullopt;
                   }
                   return resolved_map;
               },
               [this](const std::string& stem) {
                   nav_map_stems.push_back(stem);
                   return true;
               },
               [this]() { ++cancel_nav_count; },
               [this]() -> std::optional<runner::Pose> { return std::nullopt; },
               [this]() { return clock; }) {}

    static runner::RunnerConfig make_config() {
        runner::RunnerConfig config;
        config.config_directory = "/cfg";
        config.config_mapping = "livox_2d.lua";
        config.config_localization = "livox_2d_localization_fast_reloc.lua";
        config.map_save_directory = "/maps";
        return config;
    }
};

const runner::Emission* last_with_status(const runner::RunnerCore& core) {
    const auto& emissions = core.emissions();
    for (int index = static_cast<int>(emissions.size()) - 1; index >= 0; --index) {
        if (emissions[static_cast<std::size_t>(index)].has_status) {
            return &emissions[static_cast<std::size_t>(index)];
        }
    }
    return nullptr;
}

bool started(const FakeCartographer& cartographer, const std::string& entry) {
    return std::find(cartographer.started.begin(), cartographer.started.end(), entry) !=
           cartographer.started.end();
}

int count_event(const runner::RecordingExploration& explore, const std::string& name) {
    int count = 0;
    for (const std::string& event : explore.events()) {
        if (event == name) {
            ++count;
        }
    }
    return count;
}

// The robot boots idle: no Cartographer, no exploration.
void test_startup() {
    World w;
    EXPECT(w.core.mode() == runner::RunnerCore::kStartup);
    w.core.start();
    EXPECT(w.core.mode() == runner::RunnerCore::kStandby);
    EXPECT(!w.cartographer.running());
}

// mode:mapping starts the mapping Cartographer and stops exploration.
void test_mapping() {
    World w;
    w.core.start();
    w.core.command("mode:mapping");
    EXPECT(w.core.mode() == runner::RunnerCore::kMapping);
    EXPECT(w.cartographer.running());
    EXPECT(started(w.cartographer, "mapping"));
    EXPECT(w.cancel_nav_count == 1);

    World fail;
    fail.cartographer.mapping_ok = false;
    fail.core.start();
    fail.core.command("mode:mapping");
    EXPECT(fail.core.mode() == runner::RunnerCore::kError);
}

// mode:localization (no name) localizes against the resolved map.
void test_localization() {
    World w;
    w.have_resolved_map = true;
    w.resolved_map = runner::MapPaths{"/maps/meeting_room.pbstream",
                                      "/maps/meeting_room.yaml"};
    w.core.start();
    w.core.command("mode:localization");
    EXPECT(w.core.mode() == runner::RunnerCore::kLocalization);
    EXPECT(w.cartographer.running());
    EXPECT(started(w.cartographer, "localization:/maps/meeting_room.pbstream"));
    EXPECT(w.cancel_nav_count == 1);

    // No map resolved -> ERROR.
    World none;
    none.core.start();
    none.core.command("mode:localization");
    EXPECT(none.core.mode() == runner::RunnerCore::kError);
}

// load_map <name> localizes against the named map.
void test_load_map() {
    World w;
    w.have_resolved_map = true;
    w.resolved_map = runner::MapPaths{"/maps/office.pbstream", "/maps/office.yaml"};
    w.core.start();
    w.core.command("load_map office");
    EXPECT(w.core.mode() == runner::RunnerCore::kLocalization);
    EXPECT(started(w.cartographer, "localization:/maps/office.pbstream"));
    EXPECT(w.cancel_nav_count == 1);

    // start_localization failure -> ERROR.
    World fail;
    fail.have_resolved_map = true;
    fail.resolved_map = runner::MapPaths{"/maps/office.pbstream", "/maps/office.yaml"};
    fail.cartographer.localization_ok = false;
    fail.core.start();
    fail.core.command("load_map office");
    EXPECT(fail.core.mode() == runner::RunnerCore::kError);
}

// mode:sensors stops Cartographer; mode:auto_mapping starts mapping + exploration.
void test_sensors_and_auto() {
    World w;
    w.have_resolved_map = true;
    w.resolved_map = runner::MapPaths{"/maps/m.pbstream", "/maps/m.yaml"};
    w.core.start();
    w.core.command("mode:mapping");
    w.core.command("mode:sensors");
    EXPECT(w.core.mode() == runner::RunnerCore::kStandby);
    EXPECT(!w.cartographer.running());
    EXPECT(w.cancel_nav_count == 2);

    World auto_w;
    auto_w.core.start();
    auto_w.core.command("mode:auto_mapping");
    EXPECT(auto_w.core.mode() == runner::RunnerCore::kAutoMapping);
    EXPECT(started(auto_w.cartographer, "mapping"));
    EXPECT(count_event(auto_w.explore, "launch") == 1);
    EXPECT(auto_w.cancel_nav_count == 0);
}

// save_map writes the .pbstream and renders the .pgm + .yaml navigation map.
void test_save_map() {
    World w;
    w.core.start();
    w.core.command("mode:mapping");
    w.core.command("save_map office");
    EXPECT(w.carto.writes.size() == 1);
    EXPECT(w.carto.writes[0] == "/maps/office.pbstream");
    EXPECT(w.nav_map_stems.size() == 1);
    EXPECT(w.nav_map_stems[0] == "/maps/office");

    // No name -> timestamped stem.
    World unnamed;
    unnamed.core.start();
    unnamed.core.command("mode:mapping");
    unnamed.core.command("save_map");
    EXPECT(unnamed.carto.writes.size() == 1);
    EXPECT(unnamed.nav_map_stems.size() == 1);
    EXPECT(unnamed.carto.writes[0].find("/maps/map_") == 0);
}

// shutdown stops Cartographer and records the shutdown patterns.
void test_shutdown() {
    World w;
    w.have_resolved_map = true;
    w.resolved_map = runner::MapPaths{"/maps/m.pbstream", "/maps/m.yaml"};
    w.core.start();
    w.core.command("mode:mapping");
    w.core.command("shutdown");
    EXPECT(w.core.mode() == runner::RunnerCore::kShutdown);
    EXPECT(!w.cartographer.running());
    EXPECT(w.shutdown.patterns().size() == 3);
    EXPECT(w.cancel_nav_count == 2);
}

}  // namespace

int main() {
    test_startup();
    test_mapping();
    test_localization();
    test_load_map();
    test_sensors_and_auto();
    test_save_map();
    test_shutdown();
    if (g_fails != 0) {
        std::cerr << "LOGIC_FAIL checks=" << g_checks << " fails=" << g_fails << "\n";
        return 1;
    }
    std::cout << "LOGIC_PASS checks=" << g_checks << "\n";
    return 0;
}
