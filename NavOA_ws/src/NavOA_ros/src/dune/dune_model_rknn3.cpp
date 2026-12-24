/*
RKNN3 DUNE forward. Selected only by RKNN_BACKEND=rknpu3.
The lam / distance / sort below is the same float32 sequence as dune_model.cpp.
Calls follow rknn3_api.h from RKNN3 SDK V1.0.4: find the native device,
rknn3_init, rknn3_load_model_from_path, one core with RKNN3_NPU_CORE_0,
rknn3_query, rknn3_create_mem, rknn3_mem_sync, rknn3_run,
rknn3_destroy_mem, rknn3_destroy. Logical float32 elements are copied.
aligned_size padding is zeroed and is not read back as data.

GPL-3.0-or-later.
*/
#include "dune_model.hpp"

#include "rknn3_api.h"

#include <fstream>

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

bool dims_are(const rknn3_tensor_attr& attr, std::initializer_list<uint32_t> expected) {
    if (attr.n_dims != expected.size()) return false;
    size_t index = 0;
    for (uint32_t value : expected) {
        if (attr.shape[index++] != value) return false;
    }
    return true;
}

bool query_attr(rknn3_context context, rknn3_query_cmd command, uint32_t index, rknn3_tensor_attr* attr) {
    std::memset(attr, 0, sizeof(*attr));
    attr->index = index;
    return rknn3_query(context, command, attr, sizeof(*attr)) == RKNN3_SUCCESS;
}

bool stride_contiguous(const rknn3_tensor_attr& attr) {
    if (attr.n_stride < attr.n_dims || attr.n_dims == 0) return true;
    uint64_t expect = 1;
    for (int dim = static_cast<int>(attr.n_dims) - 1; dim >= 0; --dim) {
        if (attr.stride[dim] != expect) return false;
        expect *= attr.shape[dim];
    }
    return true;
}

std::string lower_copy(const char* text) {
    std::string out = text ? text : "";
    for (char& ch : out) {
        if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
    }
    return out;
}

std::string weight_path_for(const std::string& model_path) {
    const std::string suffix = ".rknn";
    if (model_path.size() >= suffix.size() &&
        model_path.compare(model_path.size() - suffix.size(), suffix.size(), suffix) == 0) {
        return model_path.substr(0, model_path.size() - suffix.size()) + ".weight";
    }
    return model_path + ".weight";
}

bool readable_file(const std::string& path) {
    std::ifstream input(path, std::ios::binary);
    return static_cast<bool>(input);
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
    rknn3_context context = 0;
    rknn3_tensor_mem* input_mem = nullptr;
    rknn3_tensor_mem* output_mem = nullptr;
    rknn3_tensor_attr input_attr{};
    rknn3_tensor_attr output_attr{};
    bool ready = false;
    std::string init_status;
    std::string model_path;
    std::string weight_path;
    int edge = 0;
    bool output_channel_first = false;
    int calls = 0;

    ~Impl() {
        if (context != 0) {
            if (input_mem != nullptr) rknn3_destroy_mem(context, input_mem);
            if (output_mem != nullptr) rknn3_destroy_mem(context, output_mem);
            rknn3_destroy(context);
        }
    }

    bool run_chunk(const float* chunk_1x100x2, float* rows_100_by_edge) {
        const size_t input_bytes = static_cast<size_t>(kChunk) * 2 * sizeof(float);
        const size_t output_bytes = static_cast<size_t>(kChunk) * static_cast<size_t>(edge) * sizeof(float);
        if (input_mem == nullptr || output_mem == nullptr || input_mem->virt_addr == nullptr ||
            output_mem->virt_addr == nullptr || input_mem->size < input_bytes || output_mem->size < output_bytes) {
            return false;
        }
        if (input_attr.dtype != RKNN3_TENSOR_FLOAT32 || output_attr.dtype != RKNN3_TENSOR_FLOAT32) return false;
        if (!stride_contiguous(input_attr) || !stride_contiguous(output_attr)) return false;
        std::memset(input_mem->virt_addr, 0, static_cast<size_t>(input_mem->size));
        std::memcpy(input_mem->virt_addr, chunk_1x100x2, input_bytes);
        if (rknn3_mem_sync(context, input_mem, RKNN3_MEMORY_SYNC_TO_DEVICE) != RKNN3_SUCCESS) return false;
        rknn3_tensor input{};
        input.mem = input_mem;
        input.attr = &input_attr;
        rknn3_tensor output{};
        output.mem = output_mem;
        output.attr = &output_attr;
        const int run_ret = rknn3_run(context, &input, 1, &output, 1);
        if (run_ret != RKNN3_SUCCESS) {
            std::fprintf(stderr, "NavOA rknn3_run %d\n", run_ret);
            return false;
        }
        if (calls == 0) std::fprintf(stderr, "NavOA rknn3_run 0\n");
        ++calls;
        if (rknn3_mem_sync(context, output_mem, RKNN3_MEMORY_SYNC_FROM_DEVICE) != RKNN3_SUCCESS) return false;
        const float* source = static_cast<const float*>(output_mem->virt_addr);
        if (!output_channel_first) {
            std::memcpy(rows_100_by_edge, source, output_bytes);
        } else {
            for (int channel = 0; channel < edge; ++channel) {
                for (int point = 0; point < kChunk; ++point) {
                    rows_100_by_edge[point * edge + channel] = source[channel * kChunk + point];
                }
            }
        }
        return true;
    }

    Inference infer_rows(const float* points_n2, int point_count) {
        if (!ready) return failed_infer(init_status.empty() ? "rknn_failed" : init_status);
        if (point_count <= 0 || edge <= 0) return failed_infer("invalid_input");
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
    impl_->weight_path = weight_path_for(model_path);
    if (!readable_file(impl_->model_path) || !readable_file(impl_->weight_path)) {
        impl_->init_status = "rknn_failed";
        return;
    }
    rknn3_devices devices;
    std::memset(&devices, 0, sizeof(devices));
    if (rknn3_find_devices(&devices) != RKNN3_SUCCESS) {
        impl_->init_status = "rknn_failed";
        return;
    }
    int selected = -1;
    for (uint32_t i = 0; i < devices.n_devices; ++i) {
        const std::string type = lower_copy(devices.devices[i].type);
        const std::string id = lower_copy(devices.devices[i].id);
        const bool coprocessor = type.find("rk182") != std::string::npos || type.find("rkcp") != std::string::npos ||
                                 id.find("rk182") != std::string::npos;
        const bool native = type.find("native") != std::string::npos || type.find("rknpu") != std::string::npos ||
                            type.find("rk3572") != std::string::npos || id.find("native") != std::string::npos;
        if (native && selected < 0) selected = static_cast<int>(i);
        if (!coprocessor && !native && selected < 0) selected = static_cast<int>(i);
    }
    rknn3_init_extend init_extend;
    std::memset(&init_extend, 0, sizeof(init_extend));
    rknn3_init_extend* extend_arg = nullptr;
    if (selected >= 0) {
        init_extend.device_id = devices.devices[selected].id;
        extend_arg = &init_extend;
    } else if (devices.n_devices != 0) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (rknn3_init(&impl_->context, extend_arg) != RKNN3_SUCCESS || impl_->context == 0) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (rknn3_load_model_from_path(impl_->context, impl_->model_path.c_str(), impl_->weight_path.c_str()) !=
        RKNN3_SUCCESS) {
        impl_->init_status = "rknn_failed";
        return;
    }
    uint32_t core_num = 0;
    if (rknn3_query(impl_->context, RKNN3_QUERY_CORE_NUMBER, &core_num, sizeof(core_num)) != RKNN3_SUCCESS ||
        core_num != 1) {
        impl_->init_status = "rknn_failed";
        return;
    }
    rknn3_config config;
    std::memset(&config, 0, sizeof(config));
    config.run_core_mask = RKNN3_NPU_CORE_0;
    if (rknn3_model_init(impl_->context, &config) != RKNN3_SUCCESS) {
        impl_->init_status = "rknn_failed";
        return;
    }
    rknn3_input_output_num io;
    std::memset(&io, 0, sizeof(io));
    if (rknn3_query(impl_->context, RKNN3_QUERY_IN_OUT_NUM, &io, sizeof(io)) != RKNN3_SUCCESS || io.n_input != 1 ||
        io.n_output != 1) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (!query_attr(impl_->context, RKNN3_QUERY_INPUT_ATTR, 0, &impl_->input_attr) ||
        !query_attr(impl_->context, RKNN3_QUERY_OUTPUT_ATTR, 0, &impl_->output_attr)) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (impl_->input_attr.dtype != RKNN3_TENSOR_FLOAT32 || impl_->output_attr.dtype != RKNN3_TENSOR_FLOAT32 ||
        impl_->input_attr.n_elems != static_cast<uint32_t>(kChunk * 2) ||
        (!dims_are(impl_->input_attr, {1, 100, 2}) && !dims_are(impl_->input_attr, {100, 2}))) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (impl_->output_attr.n_elems != static_cast<uint32_t>(kChunk * 4) ||
        !dims_are(impl_->output_attr, {1, 100, 4})) {
        impl_->init_status = "rknn_failed";
        return;
    }
    if (!stride_contiguous(impl_->input_attr) || !stride_contiguous(impl_->output_attr)) {
        impl_->init_status = "rknn_failed";
        return;
    }
    impl_->edge = 4;
    impl_->output_channel_first = dims_are(impl_->output_attr, {1, static_cast<uint32_t>(impl_->edge), 100});
    if (!impl_->output_channel_first &&
        !dims_are(impl_->output_attr, {1, 100, static_cast<uint32_t>(impl_->edge)}) &&
        !dims_are(impl_->output_attr, {100, static_cast<uint32_t>(impl_->edge)}) &&
        impl_->output_attr.layout != RKNN3_TENSOR_NHWC && impl_->output_attr.layout != RKNN3_TENSOR_UNDEFINED) {
        impl_->init_status = "rknn_failed";
        return;
    }
    const uint64_t input_need = static_cast<uint64_t>(kChunk) * 2 * sizeof(float);
    const uint64_t output_need = static_cast<uint64_t>(kChunk) * static_cast<uint64_t>(impl_->edge) * sizeof(float);
    const uint64_t input_size = impl_->input_attr.aligned_size == 0 ? input_need : impl_->input_attr.aligned_size;
    const uint64_t output_size = impl_->output_attr.aligned_size == 0 ? output_need : impl_->output_attr.aligned_size;
    if (input_size < input_need || output_size < output_need) {
        impl_->init_status = "rknn_failed";
        return;
    }
    impl_->input_mem = rknn3_create_mem(impl_->context, input_size, impl_->input_attr.core_id, RKNN3_FLAG_MEMORY_CACHEABLE);
    impl_->output_mem =
        rknn3_create_mem(impl_->context, output_size, impl_->output_attr.core_id, RKNN3_FLAG_MEMORY_CACHEABLE);
    if (impl_->input_mem == nullptr || impl_->output_mem == nullptr || impl_->input_mem->virt_addr == nullptr ||
        impl_->output_mem->virt_addr == nullptr) {
        impl_->init_status = "rknn_failed";
        return;
    }
    std::memset(impl_->input_mem->virt_addr, 0, static_cast<size_t>(impl_->input_mem->size));
    std::memset(impl_->output_mem->virt_addr, 0, static_cast<size_t>(impl_->output_mem->size));
    impl_->ready = true;
    impl_->init_status = "ok";
    std::fprintf(stderr, "NavOA rknn3 init ok core_mask=0x1 model=%s\n", impl_->model_path.c_str());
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
            result.min_distance = *std::min_element(distance.begin(), distance.end());
        }
    }
    return result;
}

}  // namespace dune
}  // namespace navoa
