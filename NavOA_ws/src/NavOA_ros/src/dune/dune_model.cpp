/*
DUNE forward: production chunking, then the float32 lam / distance / sort in dune.py.

GPL-3.0-or-later.
*/
#include "dune_model.hpp"

#include "rknn_api.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace navoa {
namespace dune {
namespace {

constexpr int kChunk = 100;

bool finite_range(const float* data, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) return false;
    }
    return true;
}

bool dims_are(const rknn_tensor_attr& attr, std::initializer_list<uint32_t> expected) {
    if (attr.n_dims != expected.size()) return false;
    size_t index = 0;
    for (uint32_t value : expected) {
        if (attr.dims[index++] != value) return false;
    }
    return true;
}

rknn_tensor_attr query_attr(rknn_context context, rknn_query_cmd command, uint32_t index) {
    rknn_tensor_attr attr;
    std::memset(&attr, 0, sizeof(attr));
    attr.index = index;
    if (rknn_query(context, command, &attr, sizeof(attr)) != RKNN_SUCC) {
        std::memset(&attr, 0, sizeof(attr));
    }
    return attr;
}

Result failed(const std::string& status) {
    Result result;
    result.ok = false;
    result.status = status;
    result.inference_calls = 0;
    return result;
}

Inference failed_infer(const std::string& status) {
    Inference result;
    result.ok = false;
    result.status = status;
    result.inference_calls = 0;
    return result;
}

}  // namespace

struct Model::Impl {
    rknn_context context = 0;
    bool ready = false;
    std::string init_status;
    std::string model_path;
    int edge = 0;
    rknn_tensor_format input_format = RKNN_TENSOR_NHWC;
    bool output_channel_first = false;
    int calls = 0;

    ~Impl() {
        if (context != 0) rknn_destroy(context);
    }

    bool run_chunk(const float* chunk_1x100x2, float* rows_100_by_edge) {
        rknn_input input;
        std::memset(&input, 0, sizeof(input));
        input.index = 0;
        input.buf = const_cast<float*>(chunk_1x100x2);
        input.size = static_cast<uint32_t>(kChunk * 2 * sizeof(float));
        input.pass_through = 0;
        input.type = RKNN_TENSOR_FLOAT32;
        input.fmt = input_format;
        if (rknn_inputs_set(context, 1, &input) != RKNN_SUCC) return false;
        if (rknn_run(context, nullptr) != RKNN_SUCC) return false;
        ++calls;

        rknn_output output;
        std::memset(&output, 0, sizeof(output));
        output.want_float = 1;
        output.is_prealloc = 0;
        output.index = 0;
        if (rknn_outputs_get(context, 1, &output, nullptr) != RKNN_SUCC) return false;
        const size_t nfloat = output.size / sizeof(float);
        const bool size_ok = output.buf != nullptr && nfloat == static_cast<size_t>(kChunk * edge);
        if (size_ok) {
            const float* source = static_cast<const float*>(output.buf);
            if (!output_channel_first) {
                std::memcpy(rows_100_by_edge, source, nfloat * sizeof(float));
            } else {
                for (int channel = 0; channel < edge; ++channel) {
                    for (int point = 0; point < kChunk; ++point) {
                        rows_100_by_edge[point * edge + channel] = source[channel * kChunk + point];
                    }
                }
            }
        }
        rknn_outputs_release(context, 1, &output);
        return size_ok;
    }

    Inference infer_rows(const float* points_n2, int point_count) {
        if (!ready) return failed_infer(init_status.empty() ? "rknn_failed" : init_status);
        if (point_count < 0 || edge <= 0) return failed_infer("invalid_input");
        if (point_count == 0) return failed_infer("invalid_input");
        if (points_n2 == nullptr || !finite_range(points_n2, static_cast<size_t>(point_count) * 2)) {
            return failed_infer("invalid_input");
        }

        const int calls_before = calls;
        Inference result;
        result.edge_dim = edge;
        result.mu_rows.assign(static_cast<size_t>(point_count) * static_cast<size_t>(edge), 0.f);
        std::vector<float> chunk(static_cast<size_t>(kChunk) * 2, 0.f);
        std::vector<float> rows(static_cast<size_t>(kChunk) * static_cast<size_t>(edge), 0.f);
        for (int start = 0; start < point_count; start += kChunk) {
            const int valid = std::min(kChunk, point_count - start);
            std::fill(chunk.begin(), chunk.end(), 0.f);
            std::memcpy(chunk.data(), points_n2 + static_cast<size_t>(start) * 2,
                        static_cast<size_t>(valid) * 2 * sizeof(float));
            if (!run_chunk(chunk.data(), rows.data())) {
                Inference failed_result = failed_infer("rknn_failed");
                failed_result.inference_calls = calls - calls_before;
                return failed_result;
            }
            std::memcpy(result.mu_rows.data() + static_cast<size_t>(start) * static_cast<size_t>(edge), rows.data(),
                        static_cast<size_t>(valid) * static_cast<size_t>(edge) * sizeof(float));
        }
        result.ok = true;
        result.status = "ok";
        result.inference_calls = calls - calls_before;
        return result;
    }
};

Model::Model(const std::string& model_path) : impl_(new Impl) {
    impl_->model_path = model_path;
    fprintf(stderr, "[dune_model] loading model: %s\n", model_path.c_str());
    int ret = rknn_init(&impl_->context, const_cast<char*>(impl_->model_path.c_str()), 0, 0, nullptr);
    if (ret != RKNN_SUCC || impl_->context == 0) {
        impl_->init_status = "rknn_init_failed";
        fprintf(stderr, "[dune_model] rknn_init FAILED (ret=%d)\n", ret);
        return;
    }
    rknn_sdk_version version;
    std::memset(&version, 0, sizeof(version));
    if (rknn_query(impl_->context, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) != RKNN_SUCC ||
        std::strstr(version.api_version, "2.3.2") == nullptr) {
        impl_->init_status = "sdk_version_mismatch";
        fprintf(stderr, "[dune_model] SDK version mismatch: api_version='%s' (need 2.3.2)\n",
                version.api_version);
        return;
    }
    rknn_input_output_num io;
    std::memset(&io, 0, sizeof(io));
    if (rknn_query(impl_->context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != RKNN_SUCC || io.n_input != 1 ||
        io.n_output != 1) {
        impl_->init_status = "io_mismatch";
        fprintf(stderr, "[dune_model] IO num mismatch: n_input=%d n_output=%d\n", io.n_input, io.n_output);
        return;
    }
    const rknn_tensor_attr input = query_attr(impl_->context, RKNN_QUERY_INPUT_ATTR, 0);
    const rknn_tensor_attr output = query_attr(impl_->context, RKNN_QUERY_OUTPUT_ATTR, 0);
    if (input.n_elems != static_cast<uint32_t>(kChunk * 2) ||
        (!dims_are(input, {1, 100, 2}) && !dims_are(input, {100, 2}))) {
        impl_->init_status = "input_shape_mismatch";
        fprintf(stderr, "[dune_model] input shape mismatch: n_elems=%u\n", input.n_elems);
        return;
    }
    impl_->input_format = input.fmt == RKNN_TENSOR_UNDEFINED ? RKNN_TENSOR_NHWC : input.fmt;
    if (output.n_elems % static_cast<uint32_t>(kChunk) != 0 || output.n_elems == 0) {
        impl_->init_status = "output_shape_mismatch";
        fprintf(stderr, "[dune_model] output shape mismatch: n_elems=%u\n", output.n_elems);
        return;
    }
    impl_->edge = static_cast<int>(output.n_elems / static_cast<uint32_t>(kChunk));
    impl_->output_channel_first = dims_are(output, {1, static_cast<uint32_t>(impl_->edge), 100});
    if (!impl_->output_channel_first && !dims_are(output, {1, 100, static_cast<uint32_t>(impl_->edge)}) &&
        !dims_are(output, {100, static_cast<uint32_t>(impl_->edge)}) && output.fmt != RKNN_TENSOR_NHWC &&
        output.fmt != RKNN_TENSOR_UNDEFINED) {
        impl_->init_status = "output_fmt_mismatch";
        fprintf(stderr, "[dune_model] output fmt mismatch\n");
        return;
    }
    impl_->ready = true;
    impl_->init_status = "ok";
    fprintf(stderr, "[dune_model] READY: edge=%d input_fmt=%d channel_first=%d\n",
            impl_->edge, static_cast<int>(impl_->input_format),
            static_cast<int>(impl_->output_channel_first));
}

Model::~Model() { delete impl_; }

bool Model::ready() const { return impl_->ready; }

const std::string& Model::init_status() const { return impl_->init_status; }

int Model::model_edge() const { return impl_->edge; }

Inference Model::infer_points(const std::vector<float>& points_n2, int point_count) {
    if (point_count > 0 && points_n2.size() != static_cast<size_t>(point_count) * 2) {
        return failed_infer("invalid_input");
    }
    if (point_count == 0) return failed_infer("invalid_input");
    return impl_->infer_rows(points_n2.data(), point_count);
}

Result Model::forward(const Input& input) {
    if (!impl_->ready) return failed(impl_->init_status.empty() ? "rknn_failed" : impl_->init_status);
    const int frames = input.horizon + 1;
    if (input.horizon < 0 || input.point_count < 0 || input.edge_dim <= 0 || frames <= 0) {
        return failed("invalid_input");
    }
    if (input.point_count == 0) return failed("invalid_input");
    if (input.edge_dim != impl_->edge) return failed("invalid_input");

    const size_t points = static_cast<size_t>(frames) * static_cast<size_t>(input.point_count);
    const size_t flow_size = points * 2;
    if (input.point_flow.size() != flow_size || input.obstacle_points.size() != flow_size ||
        input.rotation.size() != static_cast<size_t>(frames) * 4 ||
        input.G.size() != static_cast<size_t>(input.edge_dim) * 2 ||
        input.h.size() != static_cast<size_t>(input.edge_dim)) {
        return failed("invalid_input");
    }
    if (!finite_range(input.point_flow.data(), input.point_flow.size()) ||
        !finite_range(input.rotation.data(), input.rotation.size()) ||
        !finite_range(input.obstacle_points.data(), input.obstacle_points.size()) ||
        !finite_range(input.G.data(), input.G.size()) || !finite_range(input.h.data(), input.h.size())) {
        return failed("invalid_input");
    }

    const int n = input.point_count;
    const int edge = input.edge_dim;
    std::vector<float> stacked(points * 2, 0.f);
    for (int frame = 0; frame < frames; ++frame) {
        for (int point = 0; point < n; ++point) {
            const size_t dst = (static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(point)) * 2;
            const size_t src = (static_cast<size_t>(frame) * 2 * static_cast<size_t>(n)) + static_cast<size_t>(point);
            stacked[dst] = input.point_flow[src];
            stacked[dst + 1] = input.point_flow[static_cast<size_t>(n) + src];
        }
    }

    Inference inferred = impl_->infer_rows(stacked.data(), static_cast<int>(points));
    if (!inferred.ok) {
        Result result = failed(inferred.status);
        result.inference_calls = inferred.inference_calls;
        return result;
    }

    const int total = static_cast<int>(points);
    std::vector<float> mu_all(static_cast<size_t>(edge) * static_cast<size_t>(total), 0.f);
    for (int point = 0; point < total; ++point) {
        for (int channel = 0; channel < edge; ++channel) {
            mu_all[static_cast<size_t>(channel) * static_cast<size_t>(total) + static_cast<size_t>(point)] =
                inferred.mu_rows[static_cast<size_t>(point) * static_cast<size_t>(edge) + static_cast<size_t>(channel)];
        }
    }

    Result result;
    result.ok = true;
    result.status = "ok";
    result.inference_calls = inferred.inference_calls;
    result.mu.assign(static_cast<size_t>(frames) * static_cast<size_t>(edge) * static_cast<size_t>(n), 0.f);
    result.lam.assign(static_cast<size_t>(frames) * 2 * static_cast<size_t>(n), 0.f);
    result.sorted_points.assign(flow_size, 0.f);
    result.distance.assign(static_cast<size_t>(frames) * static_cast<size_t>(n), 0.f);
    result.sort_index.assign(static_cast<size_t>(frames) * static_cast<size_t>(n), 0);

    for (int frame = 0; frame < frames; ++frame) {
        std::vector<float> mu(static_cast<size_t>(edge) * static_cast<size_t>(n), 0.f);
        std::vector<float> lam(2 * static_cast<size_t>(n), 0.f);
        std::vector<float> distance(static_cast<size_t>(n), 0.f);
        const size_t rotation = static_cast<size_t>(frame) * 4;
        /* dune.py evaluates (-R) @ G.T @ mu, left to right, in float32. */
        std::vector<float> lam_factor(static_cast<size_t>(2 * edge), 0.f);
        for (int row = 0; row < 2; ++row) {
            const float r0 = -input.rotation[rotation + static_cast<size_t>(row) * 2];
            const float r1 = -input.rotation[rotation + static_cast<size_t>(row) * 2 + 1];
            for (int channel = 0; channel < edge; ++channel) {
                lam_factor[static_cast<size_t>(row) * static_cast<size_t>(edge) + static_cast<size_t>(channel)] =
                    r0 * input.G[static_cast<size_t>(channel) * 2] + r1 * input.G[static_cast<size_t>(channel) * 2 + 1];
            }
        }
        for (int point = 0; point < n; ++point) {
            const int global = frame * n + point;
            for (int row = 0; row < 2; ++row) {
                float acc = 0.f;
                for (int channel = 0; channel < edge; ++channel) {
                    acc += lam_factor[static_cast<size_t>(row) * static_cast<size_t>(edge) + static_cast<size_t>(channel)] *
                           mu_all[static_cast<size_t>(channel) * static_cast<size_t>(total) + static_cast<size_t>(global)];
                }
                lam[static_cast<size_t>(row) * static_cast<size_t>(n) + static_cast<size_t>(point)] = acc;
            }
            std::vector<float> residual(static_cast<size_t>(edge), 0.f);
            for (int channel = 0; channel < edge; ++channel) {
                const size_t flow = (static_cast<size_t>(frame) * 2 * static_cast<size_t>(n)) + static_cast<size_t>(point);
                const float gx = input.G[static_cast<size_t>(channel) * 2] * input.point_flow[flow] +
                                 input.G[static_cast<size_t>(channel) * 2 + 1] *
                                     input.point_flow[static_cast<size_t>(n) + flow];
                residual[channel] = gx - input.h[static_cast<size_t>(channel)];
                mu[static_cast<size_t>(channel) * static_cast<size_t>(n) + static_cast<size_t>(point)] =
                    mu_all[static_cast<size_t>(channel) * static_cast<size_t>(total) + static_cast<size_t>(global)];
            }
            float dot = 0.f;
            for (int channel = 0; channel < edge; ++channel) {
                dot += mu[static_cast<size_t>(channel) * static_cast<size_t>(n) + static_cast<size_t>(point)] *
                       residual[channel];
            }
            distance[static_cast<size_t>(point)] = dot;
        }

        std::vector<int> order(static_cast<size_t>(n));
        for (int point = 0; point < n; ++point) order[static_cast<size_t>(point)] = point;
        std::stable_sort(order.begin(), order.end(), [&](int left, int right) {
            return distance[static_cast<size_t>(left)] < distance[static_cast<size_t>(right)];
        });

        for (int point = 0; point < n; ++point) {
            const int source = order[static_cast<size_t>(point)];
            result.distance[static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(point)] =
                distance[static_cast<size_t>(point)];
            result.sort_index[static_cast<size_t>(frame) * static_cast<size_t>(n) + static_cast<size_t>(point)] = source;
            for (int channel = 0; channel < edge; ++channel) {
                result.mu[(static_cast<size_t>(frame) * static_cast<size_t>(edge) + static_cast<size_t>(channel)) *
                              static_cast<size_t>(n) +
                          static_cast<size_t>(point)] =
                    mu[static_cast<size_t>(channel) * static_cast<size_t>(n) + static_cast<size_t>(source)];
            }
            for (int row = 0; row < 2; ++row) {
                result.lam[(static_cast<size_t>(frame) * 2 + static_cast<size_t>(row)) * static_cast<size_t>(n) +
                           static_cast<size_t>(point)] =
                    lam[static_cast<size_t>(row) * static_cast<size_t>(n) + static_cast<size_t>(source)];
                const size_t obs = (static_cast<size_t>(frame) * 2 * static_cast<size_t>(n)) + static_cast<size_t>(source);
                result.sorted_points[(static_cast<size_t>(frame) * 2 + static_cast<size_t>(row)) * static_cast<size_t>(n) +
                                     static_cast<size_t>(point)] =
                    input.obstacle_points[static_cast<size_t>(row) * static_cast<size_t>(n) + obs];
            }
        }
        if (frame == 0) {
            auto min_it = std::min_element(distance.begin(), distance.end());
            result.min_distance = *min_it;
            static int dbg_d0 = 0;
            if (dbg_d0 < 15) {
                const int idx = static_cast<int>(min_it - distance.begin());
                const float px = input.point_flow[static_cast<size_t>(idx)];
                const float py = input.point_flow[static_cast<size_t>(n) + static_cast<size_t>(idx)];
                const float ox = input.obstacle_points[static_cast<size_t>(idx)];
                const float oy = input.obstacle_points[static_cast<size_t>(n) + static_cast<size_t>(idx)];
                fprintf(stderr,
                        "[dune] min=%.3f idx=%d body=(%.3f,%.3f) global=(%.3f,%.3f) n=%d\n",
                        result.min_distance, idx, px, py, ox, oy, n);
                if (dbg_d0 == 0) {
                    fprintf(stderr,
                            "[dune] G=[[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f],[%.3f,%.3f]] "
                            "h=[%.3f,%.3f,%.3f,%.3f]\n",
                            input.G[0], input.G[1], input.G[2], input.G[3], input.G[4],
                            input.G[5], input.G[6], input.G[7], input.h[0], input.h[1],
                            input.h[2], input.h[3]);
                }
                dbg_d0++;
            }
        }
    }
    return result;
}

}  // namespace dune
}  // namespace navoa
