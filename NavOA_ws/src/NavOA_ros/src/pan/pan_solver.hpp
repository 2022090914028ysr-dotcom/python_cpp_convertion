/*
Independent PAN forward for the differential-drive planner.

The iteration order, point-flow transform, coefficient assembly, and stop
rule follow NavOA pan.py, nrmp.py, and robot.linear_diff_model. Those
sources are GPL-3.0-or-later, so this file is too.
*/
#ifndef NAVOA_PAN_SOLVER_HPP
#define NAVOA_PAN_SOLVER_HPP

#include <limits>
#include <string>
#include <vector>

namespace navoa {
namespace pan {

/* Production sizes used by the frozen 14-case baseline. */
constexpr int kStateDim = 3;
constexpr int kControlDim = 2;

enum class ObstacleKind {
    None,          /* obs_points is None: no DUNE, empty mu/lam, obstacle QP */
    Points,        /* (2, n) with n > 0 */
    IllegalEmpty   /* a (2, 0) tensor, which is not the None branch */
};

struct Config {
    int horizon = 5;
    float dt = 0.3f;
    int iter_num = 2;
    float iter_threshold = 0.1f;
    int dune_max_num = 100;
    int nrmp_max_num = 10;
    int edge_dim = 4;
    float q_s = 0.35f;
    float p_u = 2.5f;
    float eta = 15.f;
    float d_min = 0.01f;
    float d_max = 0.03f;
    double bk = 0.1;
    double ro_obs = 400.0;
    double speed_bound[2] = {0.5, 0.8};
    double acce_bound[2] = {0.075, 0.12};
    std::vector<float> G; /* (edge, 2), row-major */
    std::vector<float> h; /* (edge,) */
    std::string model_path;
};

/* C-order float32. nom_s/ref_s: (3, horizon+1). nom_u: (2, horizon). ref_us: (horizon,). */
struct Nominal {
    std::vector<float> nom_s;
    std::vector<float> nom_u;
    std::vector<float> ref_s;
    std::vector<float> ref_us;
};

/* points and velocity are (2, point_count), row-major, index row * count + point. */
struct Obstacle {
    ObstacleKind kind = ObstacleKind::None;
    int point_count = 0;
    std::vector<float> points;
    bool has_velocity = false;
    std::vector<float> velocity;
};

struct RoundRecord {
    int index = 0;
    std::vector<float> input_nom_s;
    std::vector<float> input_nom_u;
    bool dune_called = false;
    std::string dune_status;
    int dune_calls = 0;
    int point_count = 0;
    std::vector<float> point_flow;
    std::vector<float> rotation;
    std::vector<float> obstacle_points;
    std::vector<float> mu;
    std::vector<float> lam;
    std::vector<float> sorted_points;
    std::vector<float> A;
    std::vector<float> B;
    std::vector<float> C;
    std::vector<float> fa;
    std::vector<float> fb;
    std::vector<float> gamma_a;
    std::vector<float> gamma_b;
    bool nrmp_called = false;
    bool nrmp_publish = false;
    std::string nrmp_status;
    int setup_code = -1;
    double solver_v = 0.0;
    double solver_w = 0.0;
    std::vector<float> output_nom_s;
    std::vector<float> output_nom_u;
    bool stop_checked = false;
    bool stop = false;
    bool cold_start = false;
    float stop_diff = 0.f;
    bool stop_used_mu = false;
    bool state_updated = false;
    bool memory_before = false;
    bool memory_after = false;
};

/*
  publish is the only permission to use v and w.
  v and w are the float32 command from the last successful round
  (nom_u column 0 after the cast production stores). On failure they are 0.
*/
struct ForwardResult {
    bool publish = false;
    double v = 0.0;
    double w = 0.0;
    int executed_rounds = 0;
    int failed_round = -1;
    bool memory_present_after = false;
    std::string status;
    std::vector<RoundRecord> rounds;
};

/* One NRMP solve from already-built mu/lam/points. Does not read or write PAN memory. */
struct ListSolve {
    bool publish = false;
    std::string status;
    int setup_code = -1;
    double solver_v = 0.0;
    double solver_w = 0.0;
    std::vector<float> output_nom_s;
    std::vector<float> output_nom_u;
    std::vector<float> A;
    std::vector<float> B;
    std::vector<float> C;
    std::vector<float> fa;
    std::vector<float> fb;
    std::vector<float> gamma_a;
    std::vector<float> gamma_b;
};

struct ListInput {
    Nominal nominal;
    int point_count = 0;
    int edge_dim = 0;
    /* Empty vectors mean the None branch: fa and fb stay zero. */
    std::vector<float> mu;             /* (frames, edge, n) */
    std::vector<float> lam;            /* (frames, 2, n) */
    std::vector<float> sorted_points;  /* (frames, 2, n), global */
};

/* np.linspace(0, n-1, m).astype(int), including the exact last sample. */
std::vector<int> decimation_indices(int n, int m);

class Planner {
public:
    explicit Planner(Config config);
    ~Planner();
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;

    bool model_ready() const;
    const std::string& model_status() const;

    void reset();
    void set_distance_bounds(float d_min, float d_max);
    bool memory_present() const;
    std::vector<float> memory_nom_s() const;
    std::vector<float> memory_nom_u() const;
    /* Last successful DUNE frame-0 distance. None leaves the previous value. */
    float min_distance() const;

    ForwardResult forward(const Nominal& nominal, const Obstacle& obstacle);
    ListSolve solve_with_lists(const ListInput& input);

private:
    Config config_;
    struct ModelHolder;
    ModelHolder* model_;
    bool memory_present_ = false;
    std::vector<float> mem_s_;
    std::vector<float> mem_u_;
    std::vector<float> mem_mu_;
    std::vector<float> mem_lam_;
    int mem_frames_ = 0;
    int mem_edge_ = 0;
    int mem_n_ = 0;
    float min_distance_ = std::numeric_limits<float>::infinity();
};

}  // namespace pan
}  // namespace navoa

#endif
