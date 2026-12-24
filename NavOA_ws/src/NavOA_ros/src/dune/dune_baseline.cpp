/*
Compare the independent DUNE module with the frozen real-DUNE baselines and
the existing fixed-seed RKNN chunks. The two comparisons are reported apart.

GPL-3.0-or-later, same terms as dune_model.cpp.
*/
#include "dune_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Text {
    int horizon = 0;
    int frames = 0;
    int points = 0;
    int edge = 0;
    int ties = 0;
    int frozen_match = 0;
    int g_rows = 0;
    int g_cols = 0;
    int h_count = 0;
    std::string name;
};

std::vector<float> read_f32(const std::string& path, size_t count) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open " + path);
    std::vector<float> data(count);
    input.read(reinterpret_cast<char*>(data.data()), count * sizeof(float));
    if (!input) throw std::runtime_error("short read " + path);
    return data;
}

std::vector<int> read_i32(const std::string& path, size_t count) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open " + path);
    std::vector<int> data(count);
    input.read(reinterpret_cast<char*>(data.data()), count * sizeof(int));
    if (!input) throw std::runtime_error("short read " + path);
    return data;
}

std::string read_text(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open " + path);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

Text read_case(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open " + path);
    Text text;
    std::string key;
    while (input >> key) {
        if (key == "name") input >> text.name;
        else if (key == "horizon") input >> text.horizon;
        else if (key == "frames") input >> text.frames;
        else if (key == "points") input >> text.points;
        else if (key == "edge") input >> text.edge;
        else if (key == "ties") input >> text.ties;
        else if (key == "frozen_match") input >> text.frozen_match;
        else if (key == "g_rows") input >> text.g_rows;
        else if (key == "g_cols") input >> text.g_cols;
        else if (key == "h") input >> text.h_count;
        else throw std::runtime_error("unknown case key " + key);
    }
    return text;
}

double max_abs(const std::vector<float>& left, const std::vector<float>& right) {
    if (left.size() != right.size()) return 1.0e300;
    double worst = 0.0;
    for (size_t i = 0; i < left.size(); ++i) {
        worst = std::max(worst, static_cast<double>(std::fabs(left[i] - right[i])));
    }
    return worst;
}

bool permutation(const std::vector<int>& index, int frame, int count) {
    std::vector<int> seen(static_cast<size_t>(count), 0);
    for (int point = 0; point < count; ++point) {
        const int value = index[static_cast<size_t>(frame) * static_cast<size_t>(count) + static_cast<size_t>(point)];
        if (value < 0 || value >= count || seen[static_cast<size_t>(value)] != 0) return false;
        seen[static_cast<size_t>(value)] = 1;
    }
    return true;
}

struct ForwardStats {
    double mu = 0;
    double lam = 0;
    double points = 0;
    double distance = 0;
    double min_distance = 0;
    int index_mismatch = 0;
    int tie_mismatch = 0;
    int nontie_mismatch = 0;
    bool paired = true;
    bool ordered = true;
    bool permutation_ok = true;
    int calls = 0;
    bool ok = false;
};

ForwardStats compare_forward(const navoa::dune::Result& result, const navoa::dune::Input& input, const Text& text,
                             const std::string& dir) {
    const int frames = text.frames;
    const int n = text.points;
    const int edge = text.edge;
    const auto mu = read_f32(dir + "/mu.f32", static_cast<size_t>(frames) * static_cast<size_t>(edge) * static_cast<size_t>(n));
    const auto lam = read_f32(dir + "/lam.f32", static_cast<size_t>(frames) * 2 * static_cast<size_t>(n));
    const auto points = read_f32(dir + "/points.f32", static_cast<size_t>(frames) * 2 * static_cast<size_t>(n));
    const auto distance = read_f32(dir + "/distance.f32", static_cast<size_t>(frames) * static_cast<size_t>(n));
    const auto index = read_i32(dir + "/sort_index.i32", static_cast<size_t>(frames) * static_cast<size_t>(n));
    ForwardStats stats;
    stats.ok = result.ok;
    stats.calls = result.inference_calls;
    if (!result.ok) return stats;
    stats.mu = max_abs(result.mu, mu);
    stats.lam = max_abs(result.lam, lam);
    stats.points = max_abs(result.sorted_points, points);
    stats.distance = max_abs(result.distance, distance);
    float reference_min = distance[0];
    for (int point = 1; point < n; ++point) reference_min = std::min(reference_min, distance[static_cast<size_t>(point)]);
    stats.min_distance = std::fabs(static_cast<double>(result.min_distance) - static_cast<double>(reference_min));
    for (int frame = 0; frame < frames; ++frame) {
        stats.permutation_ok = stats.permutation_ok && permutation(result.sort_index, frame, n);
        float previous = -1.0e30f;
        for (int point = 0; point < n; ++point) {
            const size_t at = static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(point);
            const int got = result.sort_index[at];
            const int expect = index[at];
            const float got_distance = result.distance[static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(got)];
            if (point > 0 && got_distance < previous) stats.ordered = false;
            previous = got_distance;
            if (got != expect) {
                ++stats.index_mismatch;
                const float expect_distance = distance[static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(expect)];
                if (got_distance == expect_distance) ++stats.tie_mismatch;
                else ++stats.nontie_mismatch;
            }
            for (int row = 0; row < 2; ++row) {
                const float sorted = result.sorted_points[(static_cast<size_t>(frame) * 2 + static_cast<size_t>(row)) * static_cast<size_t>(n) +
                                                          static_cast<size_t>(point)];
                const float original = input.obstacle_points[(static_cast<size_t>(frame) * 2 + static_cast<size_t>(row)) * static_cast<size_t>(n) +
                                                             static_cast<size_t>(got)];
                if (sorted != original) stats.paired = false;
            }
        }
    }
    return stats;
}

std::string json_number(double value) {
    if (!std::isfinite(value)) return "null";
    std::ostringstream stream;
    stream.setf(std::ios::scientific);
    stream.precision(17);
    stream << value;
    return stream.str();
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: dune_baseline data_dir report.json\n";
        return 2;
    }
    const std::string root = argv[1];
    try {
        const std::string model = read_text(root + "/model.txt");
        const std::string model_path = model.substr(0, model.find('\n'));
        const Text robot = read_case(root + "/robot.txt");
        const auto G = read_f32(root + "/G.f32", static_cast<size_t>(robot.g_rows) * static_cast<size_t>(robot.g_cols));
        const auto h = read_f32(root + "/h.f32", static_cast<size_t>(robot.h_count));
        navoa::dune::Model dune(model_path);
        if (!dune.ready() || dune.model_edge() != robot.edge) {
            std::cerr << "rknn init failed: " << dune.init_status() << "\n";
            return 1;
        }

        const char* forwards[] = {"real_left_iter1", "real_right_iter1", "real_left_iter2"};
        const char* seeds[] = {"n100", "n37", "n250"};
        bool seed_exact = true;
        bool forward_exact = true;
        bool sort_regression = false;
        bool invalid_ok = true;
        std::ostringstream report;
        report << "{\n  \"model_edge\": " << dune.model_edge() << ",\n  \"rknn_seed\": [\n";
        for (int index = 0; index < 3; ++index) {
            const std::string dir = root + "/" + seeds[index];
            const Text text = read_case(dir + "/case.txt");
            const auto points = read_f32(dir + "/points.f32", static_cast<size_t>(text.points) * 2);
            const auto mu = read_f32(dir + "/mu.f32", static_cast<size_t>(text.points) * static_cast<size_t>(text.edge));
            const auto inferred = dune.infer_points(points, text.points);
            const double error = inferred.ok ? max_abs(inferred.mu_rows, mu) : 1.0e300;
            if (!inferred.ok || error != 0.0 || inferred.inference_calls != (text.points + 99) / 100) seed_exact = false;
            if (index) report << ",\n";
            report << "    {\"name\": \"" << seeds[index] << "\", \"ok\": " << (inferred.ok ? "true" : "false")
                   << ", \"calls\": " << inferred.inference_calls << ", \"max_abs\": " << json_number(error) << "}";
            std::cout << seeds[index] << " model_max_abs=" << error << " calls=" << inferred.inference_calls << "\n";
        }
        report << "\n  ],\n  \"forward\": [\n";
        for (int index = 0; index < 3; ++index) {
            const std::string dir = root + "/" + forwards[index];
            const Text text = read_case(dir + "/case.txt");
            if (!text.frozen_match) throw std::runtime_error(text.name + " was not checked against the frozen npz");
            navoa::dune::Input input;
            input.horizon = text.horizon;
            input.point_count = text.points;
            input.edge_dim = text.edge;
            input.point_flow = read_f32(dir + "/point_flow.f32", static_cast<size_t>(text.frames) * 2 * static_cast<size_t>(text.points));
            input.rotation = read_f32(dir + "/rotation.f32", static_cast<size_t>(text.frames) * 4);
            input.obstacle_points = read_f32(dir + "/obstacle.f32", static_cast<size_t>(text.frames) * 2 * static_cast<size_t>(text.points));
            input.G = G;
            input.h = h;
            const auto result = dune.forward(input);
            const ForwardStats stats = compare_forward(result, input, text, dir);
            const bool values_exact = stats.mu == 0.0 && stats.lam == 0.0 && stats.points == 0.0 && stats.distance == 0.0 &&
                                      stats.min_distance == 0.0;
            if (!result.ok || !values_exact || !stats.paired || !stats.ordered || !stats.permutation_ok) forward_exact = false;
            if (stats.nontie_mismatch != 0 || !stats.paired) sort_regression = true;
            if (index) report << ",\n";
            report << "    {\"name\": \"" << text.name << "\", \"ok\": " << (result.ok ? "true" : "false")
                   << ", \"calls\": " << result.inference_calls
                   << ", \"mu_max_abs\": " << json_number(stats.mu)
                   << ", \"lam_max_abs\": " << json_number(stats.lam)
                   << ", \"points_max_abs\": " << json_number(stats.points)
                   << ", \"distance_max_abs\": " << json_number(stats.distance)
                   << ", \"min_distance_abs\": " << json_number(stats.min_distance)
                   << ", \"index_mismatch\": " << stats.index_mismatch
                   << ", \"tie_mismatch\": " << stats.tie_mismatch
                   << ", \"nontie_mismatch\": " << stats.nontie_mismatch
                   << ", \"paired\": " << (stats.paired ? "true" : "false")
                   << ", \"ordered\": " << (stats.ordered ? "true" : "false")
                   << ", \"python_exact_ties\": " << text.ties << "}";
            std::cout << text.name << " mu=" << stats.mu << " lam=" << stats.lam << " points=" << stats.points
                      << " distance=" << stats.distance << " index_mismatch=" << stats.index_mismatch
                      << " nontie=" << stats.nontie_mismatch << " paired=" << stats.paired << "\n";
        }

        navoa::dune::Input empty;
        empty.horizon = 5;
        empty.point_count = 0;
        empty.edge_dim = robot.edge;
        empty.G = G;
        empty.h = h;
        const auto empty_result = dune.forward(empty);
        const bool empty_ok = !empty_result.ok && empty_result.status == "invalid_input" && empty_result.inference_calls == 0 &&
                              empty_result.mu.empty() && empty_result.lam.empty() && empty_result.sorted_points.empty();
        if (!empty_ok) invalid_ok = false;

        const Text sample = read_case(root + "/real_left_iter1/case.txt");
        navoa::dune::Input nan_input;
        nan_input.horizon = sample.horizon;
        nan_input.point_count = sample.points;
        nan_input.edge_dim = sample.edge;
        nan_input.point_flow = read_f32(root + "/real_left_iter1/point_flow.f32",
                                        static_cast<size_t>(sample.frames) * 2 * static_cast<size_t>(sample.points));
        nan_input.rotation = read_f32(root + "/real_left_iter1/rotation.f32", static_cast<size_t>(sample.frames) * 4);
        nan_input.obstacle_points = read_f32(root + "/real_left_iter1/obstacle.f32",
                                             static_cast<size_t>(sample.frames) * 2 * static_cast<size_t>(sample.points));
        nan_input.G = G;
        nan_input.h = h;
        nan_input.point_flow[0] = std::numeric_limits<float>::quiet_NaN();
        const auto nan_result = dune.forward(nan_input);
        const bool nan_ok = !nan_result.ok && nan_result.status == "invalid_input" && nan_result.inference_calls == 0 &&
                            nan_result.mu.empty();
        if (!nan_ok) invalid_ok = false;

        navoa::dune::Input short_input = nan_input;
        short_input.point_flow[0] = 0.f;
        short_input.point_flow.pop_back();
        const auto short_result = dune.forward(short_input);
        const bool short_ok = !short_result.ok && short_result.status == "invalid_input" && short_result.inference_calls == 0;
        if (!short_ok) invalid_ok = false;

        const auto zero_infer = dune.infer_points({}, 0);
        const bool zero_infer_ok = !zero_infer.ok && zero_infer.status == "invalid_input" && zero_infer.inference_calls == 0 &&
                                   zero_infer.mu_rows.empty();
        if (!zero_infer_ok) invalid_ok = false;

        const bool regression = !seed_exact || !forward_exact || sort_regression || !invalid_ok;
        report << "\n  ],\n  \"invalid_input\": {\"n0\": " << (empty_ok ? "true" : "false")
               << ", \"nan\": " << (nan_ok ? "true" : "false")
               << ", \"bad_shape\": " << (short_ok ? "true" : "false")
               << ", \"n0_infer\": " << (zero_infer_ok ? "true" : "false")
               << "},\n  \"rknn_output_exact\": " << (seed_exact ? "true" : "false")
               << ",\n  \"forward_exact\": " << (forward_exact ? "true" : "false")
               << ",\n  \"sort_regression\": " << (sort_regression ? "true" : "false")
               << ",\n  \"new_behavior_regression\": " << (regression ? "true" : "false") << "\n}\n";
        std::ofstream out(argv[2]);
        out << report.str();
        std::cout << "rknn_output_exact=" << seed_exact << " forward_exact=" << forward_exact
                  << " sort_regression=" << sort_regression << " invalid_ok=" << invalid_ok << "\n";
        return regression ? 1 : 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
}
