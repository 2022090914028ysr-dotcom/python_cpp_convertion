// Pure map and frontier algorithms used by scripts/exploration_node.py.
// Numeric behavior follows that file and marl_mapping.utils.frontier.detect_frontiers.
// No ROS, SciPy, or scikit-learn types.

#ifndef MARL_MAPPING_FRONTIER_CORE_HPP_
#define MARL_MAPPING_FRONTIER_CORE_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace frontier_core {

struct GridPoint {
    int x = 0;
    int y = 0;
};

struct WorldPoint {
    double x = 0.0;
    double y = 0.0;
};

struct MapInfo {
    int width = 0;
    int height = 0;
    double resolution = 0.05;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double origin_z = 0.0;
};

struct CostmapInput {
    int width = 0;
    int height = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double yaw = 0.0;
    std::string frame;
    std::vector<int8_t> data;
};

struct RegionInput {
    bool enabled = false;
    std::string shape_mode = "convex_hull";
    double close_threshold = 2.0;
    std::vector<WorldPoint> points;
};

struct FrontierCluster {
    int cx = 0;
    int cy = 0;
    int area = 0;
    int white_border = 0;
};

struct ClassifiedMap {
    MapInfo info;
    int pad = 0;
    int raw_width = 0;
    int raw_height = 0;
    std::vector<uint8_t> obstacle;
    std::vector<uint8_t> explored;
    std::vector<uint8_t> safe_free;
    std::vector<uint8_t> free_mask;
    std::vector<int8_t> costmap;
    bool costmap_used = false;
    double explored_ratio = 0.0;
    bool region_active = false;
    int region_inside = 0;
    std::vector<uint8_t> region_mask;
};

struct SelectInput {
    std::string method = "nearest";
    int min_frontier_size = 5;
    int local_radius = 60;
    bool regional_explore = true;
    int max_frontier_resets = 3;
    int frontier_reset_count = 0;
    int snap_radius = 40;
    bool has_robot = true;
    WorldPoint robot;
    bool has_last_goal = false;
    GridPoint last_goal_grid;
    WorldPoint last_goal_world;
    std::vector<GridPoint> visited;
    std::vector<GridPoint> failed;
};

struct SelectResult {
    bool has_goal = false;
    GridPoint goal;
    WorldPoint world;
    int frontier_reset_count = 0;
    std::vector<GridPoint> visited;
    std::vector<GridPoint> failed;
    std::vector<FrontierCluster> detected;
    std::vector<FrontierCluster> ordered;
};

struct HistoryPoint {
    double wx = 0.0;
    double wy = 0.0;
    int gx = 0;
    int gy = 0;
};

struct ReprojectState {
    std::vector<GridPoint> visited;
    std::vector<GridPoint> failed;
    std::vector<GridPoint> loop_visited;
    std::vector<HistoryPoint> history;
    bool has_last_world = false;
    WorldPoint last_world;
    bool has_last_grid = false;
    GridPoint last_grid;
};

// Rejects a buffer whose length is not width * height. That is an intentional
// difference from Python, which raises inside the map callback.
bool prepare_map(const int8_t* data, std::size_t size, const MapInfo& raw,
                 int pad_cells, int inflation_cells, const std::string& map_frame,
                 const CostmapInput* costmap, const RegionInput* region,
                 ClassifiedMap& out, std::string& error);

std::vector<FrontierCluster> detect_frontiers(const std::vector<uint8_t>& obstacle,
                                              const std::vector<uint8_t>& explored,
                                              int width, int height,
                                              int min_frontier_size,
                                              const std::vector<uint8_t>* free_mask);

bool build_region_mask(const RegionInput& region, const MapInfo& map,
                       std::vector<uint8_t>& mask, int& inside_cells);

GridPoint snap_to_free_cell(int cx, int cy, const ClassifiedMap& map, int max_radius);

SelectResult select_goal(const ClassifiedMap& map, const SelectInput& input);

bool reproject_grid_state(double old_origin_x, double old_origin_y, double old_res,
                          double new_origin_x, double new_origin_y, double new_res,
                          int new_width, int new_height, ReprojectState& state);

WorldPoint cell_to_world(const MapInfo& map, int gx, int gy);

}  // namespace frontier_core

#endif
