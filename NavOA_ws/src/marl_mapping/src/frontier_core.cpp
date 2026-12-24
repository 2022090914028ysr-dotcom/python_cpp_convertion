#include "marl_mapping/frontier_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace frontier_core {
namespace {

int trunc_toward_zero(double value) {
    return static_cast<int>(value);
}

std::size_t index_of(int x, int y, int width) {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(x);
}

std::string strip_slashes(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && text[begin] == '/') {
        ++begin;
    }
    return text.substr(begin);
}

cv::Mat mat_u8(const std::vector<uint8_t>& data, int width, int height) {
    cv::Mat mat(height, width, CV_8UC1, const_cast<uint8_t*>(data.data()));
    return mat.clone();
}

cv::Mat ones3() {
    return cv::Mat::ones(3, 3, CV_8UC1);
}

std::vector<FrontierCluster> components_from(const cv::Mat& frontier, const cv::Mat& white,
                                             int min_frontier_size) {
    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int count = cv::connectedComponentsWithStats(frontier, labels, stats, centroids, 8, CV_32S);
    const int height = frontier.rows;
    const int width = frontier.cols;
    cv::Mat kernel = ones3();
    std::vector<FrontierCluster> frontiers;
    for (int label = 1; label < count; ++label) {
        const int area = stats.at<int>(label, cv::CC_STAT_AREA);
        if (area < min_frontier_size) {
            continue;
        }
        FrontierCluster cluster;
        cluster.cx = trunc_toward_zero(centroids.at<double>(label, 0));
        cluster.cy = trunc_toward_zero(centroids.at<double>(label, 1));
        cluster.area = area;
        const int left = stats.at<int>(label, cv::CC_STAT_LEFT);
        const int top = stats.at<int>(label, cv::CC_STAT_TOP);
        const int box_w = stats.at<int>(label, cv::CC_STAT_WIDTH);
        const int box_h = stats.at<int>(label, cv::CC_STAT_HEIGHT);
        const int x1 = std::max(0, left - 1);
        const int y1 = std::max(0, top - 1);
        const int x2 = std::min(width, left + box_w + 1);
        const int y2 = std::min(height, top + box_h + 1);
        cv::Mat local_labels = labels(cv::Rect(x1, y1, x2 - x1, y2 - y1));
        cv::Mat cluster_mask(local_labels.size(), CV_8UC1);
        for (int row = 0; row < local_labels.rows; ++row) {
            for (int col = 0; col < local_labels.cols; ++col) {
                cluster_mask.at<uint8_t>(row, col) =
                    local_labels.at<int>(row, col) == label ? 1 : 0;
            }
        }
        cv::Mat dilated;
        cv::dilate(cluster_mask, dilated, kernel, cv::Point(-1, -1), 1);
        cv::Mat local_white = white(cv::Rect(x1, y1, x2 - x1, y2 - y1));
        int border = 0;
        for (int row = 0; row < cluster_mask.rows; ++row) {
            for (int col = 0; col < cluster_mask.cols; ++col) {
                const uint8_t mask = cluster_mask.at<uint8_t>(row, col);
                const uint8_t ring = dilated.at<uint8_t>(row, col);
                const uint8_t known = local_white.at<uint8_t>(row, col);
                if (known && ring && mask == 0) {
                    ++border;
                }
            }
        }
        cluster.white_border = border;
        frontiers.push_back(cluster);
    }
    std::stable_sort(frontiers.begin(), frontiers.end(),
                     [](const FrontierCluster& a, const FrontierCluster& b) {
                         return a.area > b.area;
                     });
    return frontiers;
}

bool align_costmap(const ClassifiedMap& map, const CostmapInput& cost,
                   const std::string& map_frame, std::vector<int8_t>& aligned) {
    if (cost.data.empty() || cost.resolution <= 0.0 || map.info.width <= 0 ||
        map.info.height <= 0) {
        return false;
    }
    if (static_cast<int>(cost.data.size()) != cost.width * cost.height) {
        return false;
    }
    const std::string cost_frame = strip_slashes(cost.frame);
    const std::string wanted = strip_slashes(map_frame);
    if (!cost_frame.empty() && cost_frame != wanted) {
        return false;
    }
    if (std::abs(cost.yaw) > 1e-6) {
        return false;
    }
    aligned.assign(static_cast<std::size_t>(map.info.width * map.info.height), -1);
    if (std::abs(cost.resolution - map.info.resolution) <= 1e-9) {
        const double off_x_f = (cost.origin_x - map.info.origin_x) / map.info.resolution;
        const double off_y_f = (cost.origin_y - map.info.origin_y) / map.info.resolution;
        const int off_x = trunc_toward_zero(std::round(off_x_f));
        const int off_y = trunc_toward_zero(std::round(off_y_f));
        if (std::abs(off_x_f - off_x) <= 1e-5 && std::abs(off_y_f - off_y) <= 1e-5) {
            const int dst_x0 = std::max(0, off_x);
            const int dst_y0 = std::max(0, off_y);
            const int src_x0 = std::max(0, -off_x);
            const int src_y0 = std::max(0, -off_y);
            const int copy_w = std::min(cost.width - src_x0, map.info.width - dst_x0);
            const int copy_h = std::min(cost.height - src_y0, map.info.height - dst_y0);
            if (copy_w > 0 && copy_h > 0) {
                for (int row = 0; row < copy_h; ++row) {
                    for (int col = 0; col < copy_w; ++col) {
                        aligned[index_of(dst_x0 + col, dst_y0 + row, map.info.width)] =
                            cost.data[index_of(src_x0 + col, src_y0 + row, cost.width)];
                    }
                }
            }
            return true;
        }
    }
    std::vector<long long> src_x(static_cast<std::size_t>(map.info.width));
    std::vector<long long> src_y(static_cast<std::size_t>(map.info.height));
    std::vector<int> valid_x;
    std::vector<int> valid_y;
    for (int col = 0; col < map.info.width; ++col) {
        const double world_x = map.info.origin_x + col * map.info.resolution;
        src_x[static_cast<std::size_t>(col)] = static_cast<long long>(
            std::floor((world_x - cost.origin_x) / cost.resolution + 1e-9));
        if (src_x[static_cast<std::size_t>(col)] >= 0 &&
            src_x[static_cast<std::size_t>(col)] < cost.width) {
            valid_x.push_back(col);
        }
    }
    for (int row = 0; row < map.info.height; ++row) {
        const double world_y = map.info.origin_y + row * map.info.resolution;
        src_y[static_cast<std::size_t>(row)] = static_cast<long long>(
            std::floor((world_y - cost.origin_y) / cost.resolution + 1e-9));
        if (src_y[static_cast<std::size_t>(row)] >= 0 &&
            src_y[static_cast<std::size_t>(row)] < cost.height) {
            valid_y.push_back(row);
        }
    }
    if (!valid_x.empty() && !valid_y.empty()) {
        for (int row : valid_y) {
            for (int col : valid_x) {
                const long long sx = src_x[static_cast<std::size_t>(col)];
                const long long sy = src_y[static_cast<std::size_t>(row)];
                aligned[index_of(col, row, map.info.width)] =
                    cost.data[index_of(static_cast<int>(sx), static_cast<int>(sy), cost.width)];
            }
        }
    }
    return true;
}

long long dist2(int ax, int ay, int bx, int by) {
    const long long dx = static_cast<long long>(ax) - bx;
    const long long dy = static_cast<long long>(ay) - by;
    return dx * dx + dy * dy;
}

bool far_from_all(int cx, int cy, const std::vector<GridPoint>& points) {
    for (const GridPoint& point : points) {
        if (dist2(cx, cy, point.x, point.y) < 100) {
            return false;
        }
    }
    return true;
}

bool inside_region(const ClassifiedMap& map, int cx, int cy) {
    if (!map.region_active) {
        return true;
    }
    if (cx < 0 || cy < 0 || cx >= map.info.width || cy >= map.info.height) {
        return false;
    }
    return map.region_mask[index_of(cx, cy, map.info.width)] > 0;
}

std::vector<FrontierCluster> filter_frontiers(const std::vector<FrontierCluster>& detected,
                                              const ClassifiedMap& map,
                                              const std::vector<GridPoint>& visited,
                                              const std::vector<GridPoint>& failed) {
    std::vector<FrontierCluster> kept;
    for (const FrontierCluster& cluster : detected) {
        if (!inside_region(map, cluster.cx, cluster.cy)) {
            continue;
        }
        if (!visited.empty() && !far_from_all(cluster.cx, cluster.cy, visited)) {
            continue;
        }
        if (!failed.empty() && !far_from_all(cluster.cx, cluster.cy, failed)) {
            continue;
        }
        kept.push_back(cluster);
    }
    return kept;
}

void sort_frontiers(std::vector<FrontierCluster>& frontiers, const std::string& method,
                    int rx, int ry) {
    if (method == "nearest") {
        std::stable_sort(frontiers.begin(), frontiers.end(),
                         [&](const FrontierCluster& a, const FrontierCluster& b) {
                             return dist2(a.cx, a.cy, rx, ry) < dist2(b.cx, b.cy, rx, ry);
                         });
    } else if (method == "largest") {
        std::stable_sort(frontiers.begin(), frontiers.end(),
                         [](const FrontierCluster& a, const FrontierCluster& b) {
                             return a.area > b.area;
                         });
    } else if (method == "whitest") {
        std::stable_sort(frontiers.begin(), frontiers.end(),
                         [](const FrontierCluster& a, const FrontierCluster& b) {
                             if (a.white_border != b.white_border) {
                                 return a.white_border > b.white_border;
                             }
                             return a.area > b.area;
                         });
    } else if (method == "combined") {
        std::stable_sort(frontiers.begin(), frontiers.end(),
                         [&](const FrontierCluster& a, const FrontierCluster& b) {
                             const double score_a =
                                 a.area * std::max(a.white_border, 1) /
                                 std::max(static_cast<double>(dist2(a.cx, a.cy, rx, ry)), 1.0);
                             const double score_b =
                                 b.area * std::max(b.white_border, 1) /
                                 std::max(static_cast<double>(dist2(b.cx, b.cy, rx, ry)), 1.0);
                             return score_a > score_b;
                         });
    }
}

bool same_point(const GridPoint& a, const GridPoint& b) {
    return a.x == b.x && a.y == b.y;
}

}  // namespace

WorldPoint cell_to_world(const MapInfo& map, int gx, int gy) {
    WorldPoint world;
    world.x = map.origin_x + gx * map.resolution;
    world.y = map.origin_y + gy * map.resolution;
    return world;
}

std::vector<FrontierCluster> detect_frontiers(const std::vector<uint8_t>& obstacle,
                                              const std::vector<uint8_t>& explored,
                                              int width, int height,
                                              int min_frontier_size,
                                              const std::vector<uint8_t>* free_mask) {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const std::size_t cells = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if (obstacle.size() != cells || explored.size() != cells) {
        return {};
    }
    if (free_mask != nullptr && free_mask->size() != cells) {
        return {};
    }
    cv::Mat unknown(height, width, CV_8UC1);
    cv::Mat white(height, width, CV_8UC1);
    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const std::size_t id = index_of(col, row, width);
            unknown.at<uint8_t>(row, col) = explored[id] == 0 ? 1 : 0;
            white.at<uint8_t>(row, col) =
                (explored[id] > 0 && obstacle[id] == 0) ? 1 : 0;
        }
    }
    cv::Mat kernel = ones3();
    cv::Mat dilated_unknown;
    cv::dilate(unknown, dilated_unknown, kernel, cv::Point(-1, -1), 1);
    cv::Mat frontier(height, width, CV_8UC1);
    if (free_mask != nullptr) {
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                const bool free = (*free_mask)[index_of(col, row, width)] != 0;
                frontier.at<uint8_t>(row, col) =
                    (free && dilated_unknown.at<uint8_t>(row, col) > 0) ? 1 : 0;
            }
        }
    } else {
        cv::Mat obstacles = mat_u8(obstacle, width, height);
        cv::Mat safe_obstacle;
        cv::dilate(obstacles, safe_obstacle, kernel, cv::Point(-1, -1), 2);
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                const std::size_t id = index_of(col, row, width);
                frontier.at<uint8_t>(row, col) =
                    (explored[id] > 0 && safe_obstacle.at<uint8_t>(row, col) == 0 &&
                     dilated_unknown.at<uint8_t>(row, col) > 0)
                        ? 1
                        : 0;
            }
        }
    }
    return components_from(frontier, white, min_frontier_size);
}

bool build_region_mask(const RegionInput& region, const MapInfo& map,
                       std::vector<uint8_t>& mask, int& inside_cells) {
    mask.clear();
    inside_cells = 0;
    if (!region.enabled || region.points.size() < 4 || map.width <= 0 || map.height <= 0 ||
        !(map.resolution > 0.0)) {
        return false;
    }
    std::vector<cv::Point> grid_points;
    grid_points.reserve(region.points.size());
    for (const WorldPoint& point : region.points) {
        grid_points.emplace_back(trunc_toward_zero((point.x - map.origin_x) / map.resolution),
                                 trunc_toward_zero((point.y - map.origin_y) / map.resolution));
    }
    if (region.shape_mode == "polygon") {
        const WorldPoint& first = region.points.front();
        const WorldPoint& last = region.points.back();
        const double distance = std::hypot(last.x - first.x, last.y - first.y);
        if (distance > region.close_threshold) {
            return false;
        }
    }
    cv::Mat image(map.height, map.width, CV_8UC1, cv::Scalar(0));
    std::vector<std::vector<cv::Point>> polygons(1);
    if (region.shape_mode == "polygon") {
        polygons[0] = grid_points;
    } else {
        cv::convexHull(grid_points, polygons[0]);
    }
    cv::fillPoly(image, polygons, cv::Scalar(1));
    mask.resize(static_cast<std::size_t>(map.width * map.height));
    for (int row = 0; row < map.height; ++row) {
        const uint8_t* source = image.ptr<uint8_t>(row);
        std::copy(source, source + map.width,
                  mask.begin() + static_cast<std::size_t>(row * map.width));
    }
    inside_cells = static_cast<int>(std::count(mask.begin(), mask.end(), 1));
    return true;
}

bool prepare_map(const int8_t* data, std::size_t size, const MapInfo& raw,
                 int pad_cells, int inflation_cells, const std::string& map_frame,
                 const CostmapInput* costmap, const RegionInput* region,
                 ClassifiedMap& out, std::string& error) {
    out = ClassifiedMap();
    if (raw.width < 0 || raw.height < 0 || pad_cells < 0) {
        error = "map dimensions are negative";
        return false;
    }
    const std::size_t expected =
        static_cast<std::size_t>(raw.width) * static_cast<std::size_t>(raw.height);
    if (size != expected || data == nullptr) {
        error = "occupancy data length does not equal width*height";
        return false;
    }
    out.pad = pad_cells;
    out.raw_width = raw.width;
    out.raw_height = raw.height;
    out.info.resolution = raw.resolution;
    out.info.origin_z = raw.origin_z;
    std::vector<int8_t> cells;
    if (pad_cells > 0) {
        out.info.width = raw.width + 2 * pad_cells;
        out.info.height = raw.height + 2 * pad_cells;
        out.info.origin_x = raw.origin_x - pad_cells * raw.resolution;
        out.info.origin_y = raw.origin_y - pad_cells * raw.resolution;
        cells.assign(static_cast<std::size_t>(out.info.width * out.info.height), -1);
        for (int row = 0; row < raw.height; ++row) {
            for (int col = 0; col < raw.width; ++col) {
                cells[index_of(pad_cells + col, pad_cells + row, out.info.width)] =
                    data[index_of(col, row, raw.width)];
            }
        }
    } else {
        out.info.width = raw.width;
        out.info.height = raw.height;
        out.info.origin_x = raw.origin_x;
        out.info.origin_y = raw.origin_y;
        cells.assign(data, data + size);
    }
    const std::size_t cells_n = cells.size();
    out.obstacle.assign(cells_n, 0);
    out.explored.assign(cells_n, 0);
    for (std::size_t i = 0; i < cells_n; ++i) {
        out.obstacle[i] = cells[i] > 50 ? 1 : 0;
        out.explored[i] = cells[i] >= 0 ? 1 : 0;
    }
    const int ksize = 2 * inflation_cells + 1;
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(ksize, ksize));
    cv::Mat obstacles = mat_u8(out.obstacle, out.info.width, out.info.height);
    cv::Mat inflated;
    if (out.info.width > 0 && out.info.height > 0) {
        cv::dilate(obstacles, inflated, kernel, cv::Point(-1, -1), 1);
    } else {
        inflated = obstacles;
    }
    out.safe_free.assign(cells_n, 0);
    for (int row = 0; row < out.info.height; ++row) {
        for (int col = 0; col < out.info.width; ++col) {
            const std::size_t id = index_of(col, row, out.info.width);
            out.safe_free[id] =
                (out.explored[id] > 0 && inflated.at<uint8_t>(row, col) == 0) ? 1 : 0;
        }
    }
    out.costmap_used = false;
    if (costmap != nullptr) {
        std::vector<int8_t> aligned;
        if (align_costmap(out, *costmap, map_frame, aligned)) {
            out.costmap = std::move(aligned);
            out.costmap_used = true;
        }
    }
    if (out.costmap_used && out.costmap.size() == out.explored.size()) {
        out.free_mask.assign(cells_n, 0);
        for (std::size_t i = 0; i < cells_n; ++i) {
            out.free_mask[i] =
                (out.costmap[i] == 0 && out.explored[i] > 0 && out.obstacle[i] == 0) ? 1 : 0;
        }
    } else {
        out.free_mask = out.safe_free;
        out.costmap_used = false;
        out.costmap.clear();
    }
    long long obstacle_sum = 0;
    long long explored_sum = 0;
    if (pad_cells > 0) {
        for (int row = 0; row < raw.height; ++row) {
            for (int col = 0; col < raw.width; ++col) {
                const std::size_t id = index_of(pad_cells + col, pad_cells + row, out.info.width);
                obstacle_sum += out.obstacle[id];
                explored_sum += out.explored[id];
            }
        }
        const long long total = static_cast<long long>(raw.width) * raw.height;
        const long long known_free = explored_sum - obstacle_sum;
        const long long denom = std::max(total - obstacle_sum, static_cast<long long>(1));
        out.explored_ratio = static_cast<double>(known_free) / static_cast<double>(denom);
    } else {
        for (uint8_t value : out.obstacle) {
            obstacle_sum += value;
        }
        for (uint8_t value : out.explored) {
            explored_sum += value;
        }
        const long long total = static_cast<long long>(cells_n);
        const long long known_free = explored_sum - obstacle_sum;
        const long long denom = std::max(total - obstacle_sum, static_cast<long long>(1));
        out.explored_ratio = static_cast<double>(known_free) / static_cast<double>(denom);
    }
    if (region != nullptr && region->enabled && !region->points.empty()) {
        out.region_active = build_region_mask(*region, out.info, out.region_mask, out.region_inside);
    }
    error.clear();
    return true;
}

GridPoint snap_to_free_cell(int cx, int cy, const ClassifiedMap& map, int max_radius) {
    const int width = map.info.width;
    const int height = map.info.height;
    if (width <= 0 || height <= 0 || cx < 0 || cy < 0 || cx >= width || cy >= height) {
        return GridPoint{cx, cy};
    }
    std::vector<uint8_t> seen(static_cast<std::size_t>(width * height), 0);
    std::deque<std::pair<GridPoint, int>> queue;
    queue.push_back({GridPoint{cx, cy}, 0});
    seen[index_of(cx, cy, width)] = 1;
    const int dirs[8][2] = {{-1, -1}, {-1, 0}, {-1, 1}, {0, -1},
                            {0, 1},   {1, -1}, {1, 0},  {1, 1}};
    const bool have_cost = map.costmap_used && map.costmap.size() == seen.size();
    while (!queue.empty()) {
        const GridPoint current = queue.front().first;
        const int depth = queue.front().second;
        queue.pop_front();
        if (depth > max_radius) {
            break;
        }
        if (have_cost) {
            if (map.costmap[index_of(current.x, current.y, width)] == 0) {
                return current;
            }
        } else if (!map.safe_free.empty() &&
                   map.safe_free[index_of(current.x, current.y, width)] != 0) {
            return current;
        }
        for (const auto& dir : dirs) {
            const int nx = current.x + dir[0];
            const int ny = current.y + dir[1];
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
                continue;
            }
            const std::size_t id = index_of(nx, ny, width);
            if (seen[id]) {
                continue;
            }
            seen[id] = 1;
            queue.push_back({GridPoint{nx, ny}, depth + 1});
        }
    }
    return GridPoint{cx, cy};
}

SelectResult select_goal(const ClassifiedMap& map, const SelectInput& input) {
    SelectResult result;
    result.frontier_reset_count = input.frontier_reset_count;
    result.visited = input.visited;
    result.failed = input.failed;
    if (!input.has_robot || map.info.width <= 0 || map.info.height <= 0) {
        return result;
    }
    int rx = 0;
    int ry = 0;
    if (map.info.resolution > 0.0) {
        rx = trunc_toward_zero((input.robot.x - map.info.origin_x) / map.info.resolution);
        ry = trunc_toward_zero((input.robot.y - map.info.origin_y) / map.info.resolution);
    }
    rx = std::max(0, std::min(map.info.width - 1, rx));
    ry = std::max(0, std::min(map.info.height - 1, ry));

    const std::vector<uint8_t>* free_mask = map.free_mask.empty() ? nullptr : &map.free_mask;
    auto detect = [&]() {
        return detect_frontiers(map.obstacle, map.explored, map.info.width, map.info.height,
                                input.min_frontier_size, free_mask);
    };
    result.detected = detect();
    std::vector<FrontierCluster> filtered =
        filter_frontiers(result.detected, map, result.visited, result.failed);
    if (filtered.empty()) {
        ++result.frontier_reset_count;
        if (result.frontier_reset_count > input.max_frontier_resets) {
            return result;
        }
        result.visited.clear();
        result.failed.clear();
        filtered = filter_frontiers(detect(), map, result.visited, result.failed);
        if (filtered.empty()) {
            return result;
        }
    }
    std::vector<FrontierCluster> chosen = filtered;
    if (input.regional_explore && input.has_last_goal) {
        std::vector<FrontierCluster> nearby;
        const long long limit =
            static_cast<long long>(input.local_radius) * input.local_radius;
        for (const FrontierCluster& cluster : filtered) {
            if (dist2(cluster.cx, cluster.cy, input.last_goal_grid.x, input.last_goal_grid.y) <=
                limit) {
                nearby.push_back(cluster);
            }
        }
        if (!nearby.empty()) {
            chosen = std::move(nearby);
        }
    }
    sort_frontiers(chosen, input.method, rx, ry);
    result.ordered = chosen;
    for (const FrontierCluster& cluster : chosen) {
        const GridPoint snapped = snap_to_free_cell(cluster.cx, cluster.cy, map, input.snap_radius);
        if (!map.obstacle.empty() && snapped.x >= 0 && snapped.y >= 0 &&
            snapped.x < map.info.width && snapped.y < map.info.height &&
            map.obstacle[index_of(snapped.x, snapped.y, map.info.width)] != 0) {
            bool known = false;
            for (const GridPoint& point : result.failed) {
                if (same_point(point, snapped)) {
                    known = true;
                    break;
                }
            }
            if (!known) {
                result.failed.push_back(snapped);
            }
            continue;
        }
        result.has_goal = true;
        result.goal = snapped;
        result.world = cell_to_world(map.info, snapped.x, snapped.y);
        return result;
    }
    return result;
}

bool reproject_grid_state(double old_origin_x, double old_origin_y, double old_res,
                          double new_origin_x, double new_origin_y, double new_res,
                          int new_width, int new_height, ReprojectState& state) {
    if (!(old_res > 0.0) || !(new_res > 0.0)) {
        return false;
    }
    auto world_to_new = [&](double wx, double wy, GridPoint& grid) {
        grid.x = trunc_toward_zero((wx - new_origin_x) / new_res);
        grid.y = trunc_toward_zero((wy - new_origin_y) / new_res);
        return grid.x >= 0 && grid.y >= 0 && grid.x < new_width && grid.y < new_height;
    };
    auto reproject_point = [&](GridPoint point, GridPoint& grid) {
        const double wx = old_origin_x + point.x * old_res;
        const double wy = old_origin_y + point.y * old_res;
        return world_to_new(wx, wy, grid);
    };
    auto reproject_set = [&](const std::vector<GridPoint>& points) {
        std::vector<GridPoint> projected;
        for (const GridPoint& point : points) {
            GridPoint grid;
            if (reproject_point(point, grid)) {
                projected.push_back(grid);
            }
        }
        return projected;
    };
    state.visited = reproject_set(state.visited);
    state.failed = reproject_set(state.failed);
    state.loop_visited = reproject_set(state.loop_visited);
    std::vector<HistoryPoint> history;
    for (const HistoryPoint& point : state.history) {
        GridPoint grid;
        if (!world_to_new(point.wx, point.wy, grid)) {
            continue;
        }
        HistoryPoint kept = point;
        kept.gx = grid.x;
        kept.gy = grid.y;
        history.push_back(kept);
    }
    state.history = std::move(history);
    if (state.has_last_world) {
        GridPoint grid;
        if (world_to_new(state.last_world.x, state.last_world.y, grid)) {
            state.last_grid = grid;
            state.has_last_grid = true;
        } else {
            state.has_last_grid = false;
        }
    } else if (state.has_last_grid) {
        GridPoint grid;
        if (reproject_point(state.last_grid, grid)) {
            state.last_grid = grid;
        } else {
            state.has_last_grid = false;
        }
    }
    return true;
}

}  // namespace frontier_core
