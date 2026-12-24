/*
Independent DUNE forward module.

The formulas and return order follow NavOA dune.py. This file is derivative
work and is distributed under GPL-3.0-or-later.
*/
#pragma once

#include <string>
#include <vector>

namespace navoa {
namespace dune {

/* One forward call. Arrays are float32 and C-contiguous.

   point_flow and obstacle_points: (frames, 2, point_count)
     index ((frame * 2 + row) * point_count) + point
   rotation: (frames, 2, 2)
     index ((frame * 2 + row) * 2) + column
   G: (edge_dim, 2), index edge * 2 + column
   h: (edge_dim,)

   frames is horizon + 1. Every frame has the same point_count. G and h are
   the caller's tensors; this module does not invent robot geometry.
*/
struct Input {
    int horizon = 5;
    int point_count = 0;
    int edge_dim = 0;
    std::vector<float> point_flow;
    std::vector<float> rotation;
    std::vector<float> obstacle_points;
    std::vector<float> G;
    std::vector<float> h;
};

/* ok is the only permission to read the arrays or min_distance.
   On failure the arrays are empty and min_distance is not a distance.

   Return order matches dune.forward: mu, lam, sorted points.
   mu: (frames, edge_dim, point_count), after the production argsort
   lam: (frames, 2, point_count), same permutation
   sorted_points: (frames, 2, point_count), same permutation
   distance: (frames, point_count), values before sorting
   sort_index: (frames, point_count), ascending distance order
*/
struct Result {
    bool ok = false;
    std::string status;
    int inference_calls = 0;
    std::vector<float> mu;
    std::vector<float> lam;
    std::vector<float> sorted_points;
    std::vector<float> distance;
    std::vector<int> sort_index;
    float min_distance = 0.f;
};

/* Model output only, before lambda, distance, and sorting.
   mu_rows is (point_count, edge) in the same order as dune.py's concatenated
   RKNN rows, before the transpose to (edge, N).
*/
struct Inference {
    bool ok = false;
    std::string status;
    int inference_calls = 0;
    int edge_dim = 0;
    std::vector<float> mu_rows;
};

class Model {
public:
    explicit Model(const std::string& model_path);
    ~Model();

    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;

    bool ready() const;
    const std::string& init_status() const;
    int model_edge() const;

    Inference infer_points(const std::vector<float>& points_n2, int point_count);
    Result forward(const Input& input);

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace dune
}  // namespace navoa
