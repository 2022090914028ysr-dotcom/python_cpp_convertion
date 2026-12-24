/*
Compare the NRMP C++ module with the frozen baseline.

GPL-3.0-or-later, same terms as nrmp_solver.cpp.
*/
#include "nrmp_solver.hpp"

#include <zlib.h>

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct NpyArray {
    std::vector<int> shape;
    std::vector<double> data;
};

struct Reference {
    std::string name;
    std::string status;
    bool published = false;
    double v = 0.0;
    double w = 0.0;
    double objective = 0.0;
    bool has_objective = false;
    std::vector<double> state;
    std::vector<double> control;
};

struct Json {
    enum Type { Null, Number, String, Bool, Array, Object } type = Null;
    double number = 0.0;
    bool boolean = false;
    std::string text;
    std::vector<Json> array;
    std::vector<std::pair<std::string, Json>> object;

    const Json* find(const std::string& key) const {
        for (const auto& item : object) {
            if (item.first == key) return &item.second;
        }
        return nullptr;
    }
};

class Parser {
public:
    explicit Parser(std::string input) : input_(std::move(input)) {}

    Json parse() {
        skip();
        Json value = parse_value();
        skip();
        return value;
    }

private:
    std::string input_;
    size_t pos_ = 0;

    void skip() {
        while (pos_ < input_.size() && std::isspace(static_cast<unsigned char>(input_[pos_]))) ++pos_;
    }

    char peek() const { return pos_ < input_.size() ? input_[pos_] : '\0'; }

    char get() {
        if (pos_ >= input_.size()) throw std::runtime_error("json ended early");
        return input_[pos_++];
    }

    Json parse_value() {
        skip();
        const char ch = peek();
        if (ch == '{') return parse_object();
        if (ch == '[') return parse_array();
        if (ch == '"') return parse_string();
        if (ch == 't' || ch == 'f') return parse_bool();
        if (ch == 'n') return parse_null();
        if (ch == 'N' || ch == 'I') return parse_non_finite();
        return parse_number();
    }

    Json parse_object() {
        Json value;
        value.type = Json::Object;
        get();
        skip();
        if (peek() == '}') {
            get();
            return value;
        }
        while (true) {
            skip();
            Json key = parse_string();
            skip();
            if (get() != ':') throw std::runtime_error("json colon expected");
            Json child = parse_value();
            value.object.push_back({key.text, std::move(child)});
            skip();
            if (peek() == '}') {
                get();
                break;
            }
            get();
        }
        return value;
    }

    Json parse_array() {
        Json value;
        value.type = Json::Array;
        get();
        skip();
        if (peek() == ']') {
            get();
            return value;
        }
        while (true) {
            value.array.push_back(parse_value());
            skip();
            if (peek() == ']') {
                get();
                break;
            }
            get();
        }
        return value;
    }

    Json parse_null() {
        if (input_.compare(pos_, 4, "null") != 0) throw std::runtime_error("json null expected");
        pos_ += 4;
        return Json();
    }

    Json parse_non_finite() {
        Json value;
        value.type = Json::Number;
        if (input_.compare(pos_, 3, "NaN") == 0) {
            pos_ += 3;
            value.number = std::numeric_limits<double>::quiet_NaN();
            return value;
        }
        if (input_.compare(pos_, 8, "Infinity") == 0) {
            pos_ += 8;
            value.number = std::numeric_limits<double>::infinity();
            return value;
        }
        if (input_.compare(pos_, 9, "-Infinity") == 0) {
            pos_ += 9;
            value.number = -std::numeric_limits<double>::infinity();
            return value;
        }
        throw std::runtime_error("json non-finite token expected");
    }

    Json parse_string() {
        Json value;
        value.type = Json::String;
        skip();
        if (get() != '"') throw std::runtime_error("json string expected");
        while (peek() != '"') {
            char ch = get();
            if (ch == '\\') ch = get();
            value.text.push_back(ch);
        }
        get();
        return value;
    }

    Json parse_bool() {
        Json value;
        value.type = Json::Bool;
        if (peek() == 't') {
            pos_ += 4;
            value.boolean = true;
        } else {
            pos_ += 5;
            value.boolean = false;
        }
        return value;
    }

    Json parse_number() {
        Json value;
        value.type = Json::Number;
        const size_t start = pos_;
        if (peek() != '-' && !std::isdigit(static_cast<unsigned char>(peek()))) {
            throw std::runtime_error("json number expected");
        }
        if (peek() == '-') get();
        while (std::isdigit(static_cast<unsigned char>(peek()))) get();
        if (peek() == '.') {
            get();
            while (std::isdigit(static_cast<unsigned char>(peek()))) get();
        }
        if (peek() == 'e' || peek() == 'E') {
            get();
            if (peek() == '+' || peek() == '-') get();
            while (std::isdigit(static_cast<unsigned char>(peek()))) get();
        }
        value.number = std::strtod(input_.c_str() + start, nullptr);
        return value;
    }
};

std::vector<unsigned char> read_file(const std::string& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open " + path);
    return std::vector<unsigned char>(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

std::vector<unsigned char> inflate_raw(const unsigned char* data, size_t size, size_t expected) {
    std::vector<unsigned char> output(expected);
    z_stream stream{};
    stream.next_in = const_cast<Bytef*>(reinterpret_cast<const Bytef*>(data));
    stream.avail_in = static_cast<uInt>(size);
    stream.next_out = output.data();
    stream.avail_out = static_cast<uInt>(output.size());
    if (inflateInit2(&stream, -15) != Z_OK) throw std::runtime_error("inflate init failed");
    const int code = inflate(&stream, Z_FINISH);
    inflateEnd(&stream);
    if (code != Z_STREAM_END) throw std::runtime_error("inflate failed");
    output.resize(stream.total_out);
    return output;
}

std::vector<int> parse_shape(const std::string& header) {
    const size_t start = header.find('(');
    const size_t end = header.find(')', start);
    std::vector<int> shape;
    int value = 0;
    bool number = false;
    for (size_t i = start + 1; i < end; ++i) {
        if (std::isdigit(static_cast<unsigned char>(header[i]))) {
            value = value * 10 + (header[i] - '0');
            number = true;
        } else if (number) {
            shape.push_back(value);
            value = 0;
            number = false;
        }
    }
    if (number) shape.push_back(value);
    if (shape.empty()) shape.push_back(1);
    return shape;
}

NpyArray parse_npy(const std::vector<unsigned char>& bytes) {
    if (bytes.size() < 10 || std::string(bytes.begin(), bytes.begin() + 6) != "\x93NUMPY") {
        throw std::runtime_error("not an npy array");
    }
    const int major = bytes[6];
    size_t header_length = 0;
    size_t header_start = 0;
    if (major == 1) {
        header_length = static_cast<size_t>(bytes[8]) | (static_cast<size_t>(bytes[9]) << 8);
        header_start = 10;
    } else {
        header_length = static_cast<size_t>(bytes[8]) | (static_cast<size_t>(bytes[9]) << 8) |
                        (static_cast<size_t>(bytes[10]) << 16) | (static_cast<size_t>(bytes[11]) << 24);
        header_start = 12;
    }
    const std::string header(reinterpret_cast<const char*>(bytes.data() + header_start), header_length);
    if (header.find("<f8") == std::string::npos && header.find("|f8") == std::string::npos) {
        throw std::runtime_error("baseline array is not float64");
    }
    NpyArray array;
    array.shape = parse_shape(header);
    size_t count = 1;
    for (int dim : array.shape) {
        if (dim < 0) throw std::runtime_error("negative npy dimension");
        count *= static_cast<size_t>(dim);
    }
    const size_t data_start = header_start + header_length;
    if (data_start + count * sizeof(double) != bytes.size()) {
        throw std::runtime_error("npy size does not match its shape");
    }
    std::vector<double> stored(count);
    if (count > 0) std::memcpy(stored.data(), bytes.data() + data_start, count * sizeof(double));
    const bool fortran = header.find("fortran_order': True") != std::string::npos;
    if (!fortran || array.shape.size() <= 1) {
        array.data = std::move(stored);
        return array;
    }
    std::vector<size_t> fortran_stride(array.shape.size());
    size_t stride = 1;
    for (size_t axis = 0; axis < array.shape.size(); ++axis) {
        fortran_stride[axis] = stride;
        stride *= static_cast<size_t>(array.shape[axis]);
    }
    array.data.resize(count);
    std::vector<int> index(array.shape.size(), 0);
    for (size_t c_index = 0; c_index < count; ++c_index) {
        size_t fortran_index = 0;
        for (size_t axis = 0; axis < array.shape.size(); ++axis) {
            fortran_index += static_cast<size_t>(index[axis]) * fortran_stride[axis];
        }
        array.data[c_index] = stored[fortran_index];
        for (int axis = static_cast<int>(array.shape.size()) - 1; axis >= 0; --axis) {
            if (++index[axis] < array.shape[axis]) break;
            index[axis] = 0;
        }
    }
    return array;
}

std::vector<std::pair<std::string, NpyArray>> read_npz(const std::string& path) {
    const std::vector<unsigned char> zip = read_file(path);
    std::vector<std::pair<std::string, NpyArray>> arrays;
    size_t offset = 0;
    while (offset + 30 < zip.size() && zip[offset] == 'P' && zip[offset + 1] == 'K' && zip[offset + 2] == 3 &&
           zip[offset + 3] == 4) {
        const int method = zip[offset + 8] | (zip[offset + 9] << 8);
        const size_t compressed_size = static_cast<size_t>(zip[offset + 18]) |
                                       (static_cast<size_t>(zip[offset + 19]) << 8) |
                                       (static_cast<size_t>(zip[offset + 20]) << 16) |
                                       (static_cast<size_t>(zip[offset + 21]) << 24);
        const size_t uncompressed_size = static_cast<size_t>(zip[offset + 22]) |
                                         (static_cast<size_t>(zip[offset + 23]) << 8) |
                                         (static_cast<size_t>(zip[offset + 24]) << 16) |
                                         (static_cast<size_t>(zip[offset + 25]) << 24);
        const int name_length = zip[offset + 26] | (zip[offset + 27] << 8);
        const int extra_length = zip[offset + 28] | (zip[offset + 29] << 8);
        const size_t name_at = offset + 30;
        std::string name(reinterpret_cast<const char*>(zip.data() + name_at), name_length);
        const size_t data_at = name_at + name_length + extra_length;
        std::vector<unsigned char> payload;
        if (method == 0) payload.assign(zip.begin() + data_at, zip.begin() + data_at + compressed_size);
        else if (method == 8) payload = inflate_raw(zip.data() + data_at, compressed_size, uncompressed_size);
        else throw std::runtime_error("unsupported zip method in " + path);
        if (name.size() > 4 && name.substr(name.size() - 4) == ".npy") {
            arrays.push_back({name.substr(0, name.size() - 4), parse_npy(payload)});
        }
        offset = data_at + compressed_size;
    }
    return arrays;
}

const NpyArray* find_array(const std::vector<std::pair<std::string, NpyArray>>& arrays, const std::string& name) {
    for (const auto& item : arrays) {
        if (item.first == name) return &item.second;
    }
    return nullptr;
}

std::vector<double> flatten_rows(const Json& rows) {
    std::vector<double> values;
    for (const Json& row : rows.array) {
        for (const Json& item : row.array) values.push_back(item.number);
    }
    return values;
}

std::vector<Reference> load_python_reference(const std::string& path) {
    const std::vector<unsigned char> bytes = read_file(path);
    Parser parser(std::string(bytes.begin(), bytes.end()));
    const Json root = parser.parse();
    std::vector<Reference> references;
    for (const Json& item : root.array) {
        Reference reference;
        reference.name = item.find("name")->text;
        reference.status = item.find("status")->text;
        const Json* velocity = item.find("v");
        const Json* yaw = item.find("w");
        reference.published = velocity != nullptr && velocity->type == Json::Number && yaw != nullptr &&
                              yaw->type == Json::Number;
        if (reference.published) {
            reference.v = velocity->number;
            reference.w = yaw->number;
            reference.control = flatten_rows(*item.find("u"));
            reference.state = flatten_rows(*item.find("s"));
        }
        if (const Json* extra = item.find("extra")) {
            if (const Json* objective = extra->find("obj_val")) {
                if (objective->type == Json::Number && std::isfinite(objective->number)) {
                    reference.objective = objective->number;
                    reference.has_objective = true;
                }
            }
        }
        references.push_back(reference);
    }
    return references;
}

const Reference* find_reference(const std::vector<Reference>& references, const std::string& name) {
    for (const auto& reference : references) {
        if (reference.name == name) return &reference;
    }
    return nullptr;
}

double max_abs_diff(const std::vector<double>& left, const std::vector<double>& right) {
    if (left.size() != right.size() || left.empty()) return 1.0e300;
    double worst = 0.0;
    for (size_t i = 0; i < left.size(); ++i) worst = std::max(worst, std::abs(left[i] - right[i]));
    return worst;
}

double at3(const std::vector<double>& values, int rows_stride, int i, int t) { return values[i * rows_stride + t]; }

double hard_violation(const navoa::nrmp::Input& input, const navoa::nrmp::Result& result) {
    const int steps = input.horizon;
    double worst = 0.0;
    for (int i = 0; i < 3; ++i) {
        worst = std::max(worst, std::abs(at3(result.state, steps + 1, i, 0) - at3(input.nom_s, steps + 1, i, 0)));
    }
    for (int t = 0; t < steps; ++t) {
        for (int i = 0; i < 3; ++i) {
            double predicted = input.C[t * 3 + i];
            for (int j = 0; j < 3; ++j) {
                predicted += input.A[(t * 3 + i) * 3 + j] * at3(result.state, steps + 1, j, t);
                if (j < 2) predicted += input.B[(t * 3 + i) * 2 + j] * at3(result.control, steps, j, t);
            }
            worst = std::max(worst, std::abs(predicted - at3(result.state, steps + 1, i, t + 1)));
        }
        for (int i = 0; i < 2; ++i) {
            worst = std::max(worst, std::abs(at3(result.control, steps, i, t)) - input.speed_bound[i]);
        }
    }
    for (int t = 0; t < steps - 1; ++t) {
        for (int i = 0; i < 2; ++i) {
            const double change = at3(result.control, steps, i, t + 1) - at3(result.control, steps, i, t);
            worst = std::max(worst, std::abs(change) - input.acce_bound[i]);
        }
    }
    for (int t = 0; t < steps; ++t) {
        worst = std::max(worst, input.d_min - result.distance[t]);
        worst = std::max(worst, result.distance[t] - input.d_max);
    }
    return std::max(worst, 0.0);
}

navoa::nrmp::Input make_input(const std::vector<std::pair<std::string, NpyArray>>& arrays, const std::string& name) {
    navoa::nrmp::Input input;
    auto take = [&](const std::string& key) {
        const NpyArray* array = find_array(arrays, key);
        if (array == nullptr) throw std::runtime_error(name + " is missing " + key);
        return array->data;
    };
    input.nom_s = take("nom_s");
    input.gamma_a = take("gamma_a");
    input.gamma_b = take("gamma_b");
    input.A = take("A");
    input.B = take("B");
    input.C = take("C");
    input.fa = take("fa");
    input.fb = take("fb");
    /* The frozen explicit QP used the float32 parameter tensors. These three
       values are not exact in float32, and the npz does not store them. */
    input.q_s = static_cast<double>(0.35f);
    input.d_min = static_cast<double>(0.01f);
    input.d_max = static_cast<double>(0.03f);
    if (name == "dmin_above_dmax") {
        /* The npz shares the no-obstacle arrays. The illegal bounds are the
           fixed definition of this existing case, which the baseline recorded
           as an infeasible solve with no velocity. */
        input.d_min = 0.05;
        input.d_max = 0.01;
    }
    return input;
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
    if (argc != 4) {
        std::cerr << "usage: nrmp_baseline baseline_dir python_ref.json report.json\n";
        return 2;
    }
    const std::string baseline_dir = argv[1];
    const std::vector<Reference> references = load_python_reference(argv[2]);
    const char* names[] = {"no_points",
                           "three_points_padding",
                           "ten_points",
                           "points_at_robot",
                           "far_points",
                           "duplicate_points",
                           "speed_above_bound",
                           "positive_yaw_reference",
                           "negative_yaw_reference",
                           "dmin_above_dmax",
                           "nan_reference",
                           "real_left_iter1",
                           "real_right_iter1",
                           "real_left_iter2"};
    std::ofstream report(argv[3]);
    report << "{\n  \"cases\": [\n";
    bool python_ok = true;
    bool new_ecos_regression = false;
    for (int index = 0; index < 14; ++index) {
        const std::string name = names[index];
        const auto arrays = read_npz(baseline_dir + "/cases/" + name + ".npz");
        const navoa::nrmp::Input input = make_input(arrays, name);
        const navoa::nrmp::Result result = navoa::nrmp::solve(input);
        const Reference* reference = find_reference(references, name);
        if (reference == nullptr) throw std::runtime_error("missing python reference " + name);

        const bool python_publish_match = result.publish == reference->published;
        double python_u = 0.0;
        double python_s = 0.0;
        double python_obj = 0.0;
        double python_v = 0.0;
        double python_w = 0.0;
        if (result.publish && reference->published) {
            python_u = max_abs_diff(result.control, reference->control);
            python_s = max_abs_diff(result.state, reference->state);
            python_v = std::abs(result.v - reference->v);
            python_w = std::abs(result.w - reference->w);
            if (reference->has_objective) python_obj = std::abs(result.objective - reference->objective);
            if (python_u > 1.0e-6 || python_s > 1.0e-6 || python_obj > 1.0e-6 || reference->status != "solved") {
                python_ok = false;
            }
        }
        if (!python_publish_match) python_ok = false;

        bool ecos_published = false;
        double ecos_dv = 0.0;
        double ecos_dw = 0.0;
        double ecos_u = 0.0;
        double ecos_s = 0.0;
        double ecos_command_w = 0.0;
        const NpyArray* ecos_control = find_array(arrays, "ecos_u");
        const NpyArray* ecos_state = find_array(arrays, "ecos_s");
        if (ecos_control != nullptr && ecos_state != nullptr) {
            ecos_published = true;
            const double ecos_command_v = ecos_control->data[0];
            ecos_command_w = ecos_control->data[ecos_control->shape.size() == 2 ? ecos_control->shape[1] : 5];
            if (result.publish) {
                ecos_u = max_abs_diff(result.control, ecos_control->data);
                ecos_s = max_abs_diff(result.state, ecos_state->data);
                ecos_dv = std::abs(result.v - ecos_command_v);
                ecos_dw = std::abs(result.w - ecos_command_w);
            }
        }
        const bool same_turn = result.w * ecos_command_w > 0.0;
        const bool known_center = name == "points_at_robot" && result.publish && ecos_published && ecos_dv < 1.0e-3 &&
                                  ecos_dw > 0.003 && ecos_dw < 0.008 && same_turn;
        const bool opposite_turn = result.publish && ecos_published && std::abs(result.w) > 1.0e-3 &&
                                   std::abs(ecos_command_w) > 1.0e-3 && !same_turn;
        bool case_regression = result.publish != ecos_published || opposite_turn;
        if (result.publish && ecos_published && !known_center && (ecos_dv > 1.0e-3 || ecos_dw > 1.0e-3)) {
            case_regression = true;
        }
        if (name == "points_at_robot" && result.publish && ecos_published && (ecos_dv > 1.0e-3 || ecos_dw > 0.02)) {
            case_regression = true;
        }
        if (case_regression) new_ecos_regression = true;

        const double violation = result.publish ? hard_violation(input, result) : 0.0;
        if (index) report << ",\n";
        report << "    {\"name\": \"" << name << "\", \"status\": \"" << result.status
               << "\", \"publish\": " << (result.publish ? "true" : "false")
               << ", \"setup_code\": " << result.setup_code << ", \"v\": " << json_number(result.publish ? result.v : NAN)
               << ", \"w\": " << json_number(result.publish ? result.w : NAN)
               << ", \"python_u_max_abs\": " << json_number(result.publish ? python_u : NAN)
               << ", \"python_s_max_abs\": " << json_number(result.publish ? python_s : NAN)
               << ", \"python_obj_abs\": " << json_number(result.publish && reference->has_objective ? python_obj : NAN)
               << ", \"hard_violation\": " << json_number(result.publish ? violation : NAN)
               << ", \"ecos_published\": " << (ecos_published ? "true" : "false")
               << ", \"ecos_dv\": " << json_number(result.publish && ecos_published ? ecos_dv : NAN)
               << ", \"ecos_dw\": " << json_number(result.publish && ecos_published ? ecos_dw : NAN)
               << ", \"ecos_u_max_abs\": " << json_number(result.publish && ecos_published ? ecos_u : NAN)
               << ", \"known_ecos_difference\": " << (known_center ? "true" : "false")
               << ", \"new_ecos_regression\": " << (case_regression ? "true" : "false") << "}";
        std::cout << name << " status=" << result.status << " publish=" << result.publish
                  << " python_u=" << (result.publish ? python_u : -1.0)
                  << " ecos_dw=" << (result.publish && ecos_published ? ecos_dw : -1.0)
                  << " known=" << known_center << "\n";
    }
    report << "\n  ],\n  \"python_explicit_qp_match\": " << (python_ok ? "true" : "false")
           << ",\n  \"new_ecos_regression\": " << (new_ecos_regression ? "true" : "false") << "\n}\n";
    std::cout << "python_explicit_qp_match=" << python_ok << " new_ecos_regression=" << new_ecos_regression << "\n";
    return python_ok && !new_ecos_regression ? 0 : 1;
}
