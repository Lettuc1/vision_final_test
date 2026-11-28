#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace ft_nn {

struct NnArmor {
    bool is_red = false;
    bool is_large = false;
    int number = -1;                 // model index: 0 sentinel, 1..5, 6 outpost, 7/8 base
    float color_score = 0.0f;
    float number_score = 0.0f;
    float score = 0.0f;
    std::array<cv::Point2f, 4> corners;  // TL, TR, BR, BL in original image
    cv::Rect2f box;
};

struct NnParams {
    std::string model_path;
    int input_width = 640;
    int input_height = 480;
    float pad_value = 124.0f;
    float color_threshold = 0.5f;
    float number_threshold = 0.5f;
    float score_threshold = 0.5f;
    float nms_iou = 0.45f;
    int max_detections = 50;
    // Model outputs corners but no size class; this is a geometry heuristic.
    float large_aspect_threshold = 2.8f;
};

class NnArmorDetector {
public:
    explicit NnArmorDetector(const NnParams& params);
    ~NnArmorDetector();

    NnArmorDetector(const NnArmorDetector&) = delete;
    NnArmorDetector& operator=(const NnArmorDetector&) = delete;

    bool initialize(std::string& error);
    bool ready() const { return ready_; }
    std::string runtimeVersion() const;

    // Full-image 640x480 letterbox ONNX inference and decode.
    bool detect(const cv::Mat& bgr, std::vector<NnArmor>& out, std::string& error);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    NnParams params_;
    bool ready_ = false;
};

}  // namespace ft_nn
