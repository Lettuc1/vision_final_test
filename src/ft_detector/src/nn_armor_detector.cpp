#include "nn_armor_detector.h"

#include "onnxruntime_c_api.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace ft_nn {

namespace {

void throwStatus(const OrtApi* api, OrtStatus* status, const char* what) {
    if (!status) return;
    std::string msg = std::string(what) + ": " + api->GetErrorMessage(status);
    api->ReleaseStatus(status);
    throw std::runtime_error(msg);
}

float iou(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float x1 = std::max(a.x, b.x);
    const float y1 = std::max(a.y, b.y);
    const float x2 = std::min(a.x + a.width, b.x + b.width);
    const float y2 = std::min(a.y + a.height, b.y + b.height);
    const float iw = std::max(0.0f, x2 - x1);
    const float ih = std::max(0.0f, y2 - y1);
    const float inter = iw * ih;
    const float area_a = std::max(0.0f, a.width) * std::max(0.0f, a.height);
    const float area_b = std::max(0.0f, b.width) * std::max(0.0f, b.height);
    const float uni = area_a + area_b - inter;
    return uni > 1e-6f ? inter / uni : 0.0f;
}

}  // namespace

struct NnArmorDetector::Impl {
    const OrtApi* api = nullptr;
    OrtEnv* env = nullptr;
    OrtSessionOptions* options = nullptr;
    OrtSession* session = nullptr;
    OrtAllocator* allocator = nullptr;
    OrtMemoryInfo* memory_info = nullptr;
    std::string input_name;
    std::string output_name;

    ~Impl() {
        if (!api) return;
        if (session) api->ReleaseSession(session);
        if (options) api->ReleaseSessionOptions(options);
        if (env) api->ReleaseEnv(env);
        if (memory_info) api->ReleaseMemoryInfo(memory_info);
    }
};

NnArmorDetector::NnArmorDetector(const NnParams& params)
    : impl_(new Impl()), params_(params) {}

NnArmorDetector::~NnArmorDetector() = default;

std::string NnArmorDetector::runtimeVersion() const {
    const OrtApiBase* base = OrtGetApiBase();
    return base && base->GetVersionString() ? base->GetVersionString() : "unknown";
}

bool NnArmorDetector::initialize(std::string& error) {
    error.clear();
    try {
        const OrtApiBase* base = OrtGetApiBase();
        if (!base) throw std::runtime_error("OrtGetApiBase returned null");
        // The vendored C API header is newer than the runtime; API 28 is
        // supported by the ORT 1.28.2 used in this workspace and is fully
        // backward-compatible with the functions used here.
        for (uint32_t v = 28; v >= 1; --v) {
            impl_->api = base->GetApi(v);
            if (impl_->api) break;
        }
        if (!impl_->api) throw std::runtime_error("no compatible ONNX Runtime C API");

        throwStatus(impl_->api,
            impl_->api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "ft_nn", &impl_->env),
            "CreateEnv");
        throwStatus(impl_->api,
            impl_->api->CreateSessionOptions(&impl_->options), "CreateSessionOptions");
        throwStatus(impl_->api,
            impl_->api->SetSessionGraphOptimizationLevel(impl_->options, ORT_ENABLE_ALL),
            "SetSessionGraphOptimizationLevel");

        throwStatus(impl_->api,
            impl_->api->CreateSession(impl_->env, params_.model_path.c_str(),
                                      impl_->options, &impl_->session),
            "CreateSession");
        throwStatus(impl_->api,
            impl_->api->GetAllocatorWithDefaultOptions(&impl_->allocator),
            "GetAllocatorWithDefaultOptions");

        char* in = nullptr;
        char* out = nullptr;
        throwStatus(impl_->api,
            impl_->api->SessionGetInputName(impl_->session, 0, impl_->allocator, &in),
            "SessionGetInputName");
        throwStatus(impl_->api,
            impl_->api->SessionGetOutputName(impl_->session, 0, impl_->allocator, &out),
            "SessionGetOutputName");
        impl_->input_name = in ? in : "";
        impl_->output_name = out ? out : "";
        if (in) impl_->allocator->Free(impl_->allocator, in);
        if (out) impl_->allocator->Free(impl_->allocator, out);

        throwStatus(impl_->api,
            impl_->api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault,
                                            &impl_->memory_info),
            "CreateCpuMemoryInfo");

        ready_ = true;
        return true;
    } catch (const std::exception& e) {
        error = e.what();
        ready_ = false;
        return false;
    }
}

bool NnArmorDetector::detect(const cv::Mat& bgr, std::vector<NnArmor>& out,
                             std::string& error) {
    out.clear();
    error.clear();
    if (!ready_ || bgr.empty()) {
        error = "detector not ready or empty image";
        return false;
    }

    const int W = params_.input_width;
    const int H = params_.input_height;
    if (W <= 0 || H <= 0) {
        error = "invalid model input size";
        return false;
    }

    // Exact model protocol: BGR resize preserving aspect ratio, centre pad
    // with 124, BGR->RGB, /255, NCHW float32.
    const float scale = std::min(static_cast<float>(W) / bgr.cols,
                                 static_cast<float>(H) / bgr.rows);
    const int nw = std::max(1, static_cast<int>(std::lround(bgr.cols * scale)));
    const int nh = std::max(1, static_cast<int>(std::lround(bgr.rows * scale)));
    const int pad_x = (W - nw) / 2;
    const int pad_y = (H - nh) / 2;

    cv::Mat resized;
    cv::resize(bgr, resized, cv::Size(nw, nh));
    cv::Mat canvas(H, W, CV_8UC3,
                   cv::Scalar(params_.pad_value, params_.pad_value, params_.pad_value));
    resized.copyTo(canvas(cv::Rect(pad_x, pad_y, nw, nh)));

    cv::Mat rgb;
    cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);
    std::vector<float> input_data(static_cast<size_t>(3) * H * W);
    for (int y = 0; y < H; ++y) {
        const cv::Vec3b* row = rgb.ptr<cv::Vec3b>(y);
        for (int x = 0; x < W; ++x) {
            const size_t off = static_cast<size_t>(y) * W + x;
            input_data[off] = row[x][0] / 255.0f;
            input_data[static_cast<size_t>(H) * W + off] = row[x][1] / 255.0f;
            input_data[static_cast<size_t>(2) * H * W + off] = row[x][2] / 255.0f;
        }
    }

    OrtValue* input_tensor = nullptr;
    OrtValue* output_tensor = nullptr;
    OrtTensorTypeAndShapeInfo* shape_info = nullptr;
    try {
        const int64_t shape[4] = {1, 3, H, W};
        throwStatus(impl_->api,
            impl_->api->CreateTensorWithDataAsOrtValue(
                impl_->memory_info, input_data.data(),
                input_data.size() * sizeof(float), shape, 4,
                ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &input_tensor),
            "CreateTensorWithDataAsOrtValue");

        const char* input_names[1] = {impl_->input_name.c_str()};
        const char* output_names[1] = {impl_->output_name.c_str()};
        const OrtValue* inputs[1] = {input_tensor};
        throwStatus(impl_->api,
            impl_->api->Run(impl_->session, nullptr, input_names, inputs, 1,
                            output_names, 1, &output_tensor),
            "Run");

        throwStatus(impl_->api,
            impl_->api->GetTensorTypeAndShape(output_tensor, &shape_info),
            "GetTensorTypeAndShape");
        size_t dims_count = 0;
        throwStatus(impl_->api,
            impl_->api->GetDimensionsCount(shape_info, &dims_count),
            "GetDimensionsCount");
        std::vector<int64_t> dims(dims_count, 0);
        throwStatus(impl_->api,
            impl_->api->GetDimensions(shape_info, dims.data(), dims_count),
            "GetDimensions");
        size_t element_count = 0;
        throwStatus(impl_->api,
            impl_->api->GetTensorShapeElementCount(shape_info, &element_count),
            "GetTensorShapeElementCount");
        float* data = nullptr;
        throwStatus(impl_->api,
            impl_->api->GetTensorMutableData(output_tensor,
                                             reinterpret_cast<void**>(&data)),
            "GetTensorMutableData");

        if (dims_count != 3 || dims[0] != 1 || dims[1] < 21 || dims[2] <= 0 ||
            element_count < static_cast<size_t>(dims[1] * dims[2])) {
            throw std::runtime_error("unexpected output0 shape (expected [1,21,6300])");
        }

        const int attrs = static_cast<int>(dims[1]);
        const int count = static_cast<int>(dims[2]);
        std::vector<NnArmor> candidates;
        candidates.reserve(32);
        for (int i = 0; i < count; ++i) {
            float color_scores[3] = {
                data[0 * count + i], data[1 * count + i], data[2 * count + i]};
            const int color = static_cast<int>(
                std::max_element(color_scores, color_scores + 3) - color_scores);
            const float color_score = color_scores[color];
            if (color == 2 || color_score < params_.color_threshold) continue;

            float number_scores[9];
            for (int k = 0; k < 9; ++k) {
                number_scores[k] = data[(4 + k) * count + i];
            }
            const int number = static_cast<int>(
                std::max_element(number_scores, number_scores + 9) - number_scores);
            const float number_score = number_scores[number];
            if (number_score < params_.number_threshold) continue;

            const float score = color_score * number_score;
            if (score < params_.score_threshold) continue;

            // Model order: TL, BL, BR, TR.  Map canvas -> original image.
            cv::Point2f raw[4];
            bool valid = true;
            for (int k = 0; k < 4; ++k) {
                const float mx = data[(13 + 2 * k) * count + i];
                const float my = data[(14 + 2 * k) * count + i];
                const float x = (mx - pad_x) / scale;
                const float y = (my - pad_y) / scale;
                if (!std::isfinite(x) || !std::isfinite(y) ||
                    x < -1.0f || y < -1.0f || x > bgr.cols + 1.0f ||
                    y > bgr.rows + 1.0f) {
                    valid = false;
                    break;
                }
                raw[k] = cv::Point2f(std::max(0.0f, std::min(x, bgr.cols - 1.0f)),
                                     std::max(0.0f, std::min(y, bgr.rows - 1.0f)));
            }
            if (!valid) continue;

            NnArmor armor;
            armor.is_red = (color == 1);
            armor.number = number;
            armor.color_score = color_score;
            armor.number_score = number_score;
            armor.score = score;
            // Stable output order for PnP: TL, TR, BR, BL.
            armor.corners = {raw[0], raw[3], raw[2], raw[1]};

            const float top_w = cv::norm(armor.corners[0] - armor.corners[1]);
            const float bot_w = cv::norm(armor.corners[3] - armor.corners[2]);
            const float left_h = cv::norm(armor.corners[0] - armor.corners[3]);
            const float right_h = cv::norm(armor.corners[1] - armor.corners[2]);
            const float mean_w = 0.5f * (top_w + bot_w);
            const float mean_h = 0.5f * (left_h + right_h);
            if (mean_w < 3.0f || mean_h < 3.0f) continue;
            armor.is_large = (mean_w / mean_h) > params_.large_aspect_threshold;

            armor.box = cv::boundingRect(std::vector<cv::Point2f>(
                armor.corners.begin(), armor.corners.end()));
            candidates.push_back(armor);
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const NnArmor& a, const NnArmor& b) { return a.score > b.score; });
        std::vector<bool> suppressed(candidates.size(), false);
        for (size_t i = 0; i < candidates.size(); ++i) {
            if (suppressed[i]) continue;
            out.push_back(candidates[i]);
            if (static_cast<int>(out.size()) >= params_.max_detections) break;
            for (size_t j = i + 1; j < candidates.size(); ++j) {
                if (!suppressed[j] &&
                    iou(candidates[i].box, candidates[j].box) > params_.nms_iou) {
                    suppressed[j] = true;
                }
            }
        }

        impl_->api->ReleaseTensorTypeAndShapeInfo(shape_info);
        impl_->api->ReleaseValue(output_tensor);
        impl_->api->ReleaseValue(input_tensor);
        return true;
    } catch (const std::exception& e) {
        if (shape_info) impl_->api->ReleaseTensorTypeAndShapeInfo(shape_info);
        if (output_tensor) impl_->api->ReleaseValue(output_tensor);
        if (input_tensor) impl_->api->ReleaseValue(input_tensor);
        error = e.what();
        out.clear();
        return false;
    }
}

}  // namespace ft_nn
