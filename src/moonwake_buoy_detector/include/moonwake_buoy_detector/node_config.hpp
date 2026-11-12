#pragma once
#include "moonwake_buoy_detector/buoy_detection.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

inline DetectionConfig ReadDetectionConfig(rclcpp::Node& node) {
    DetectionConfig c;
    c.enable_open = node.declare_parameter<bool>("enable_open", true);
    c.min_area = node.declare_parameter<double>("min_area", 100.0);
    c.max_ratio = node.declare_parameter<double>("max_ratio", 3.0);
    const auto lower = node.declare_parameter<std::vector<int64_t>>("hsv_lower", {34, 50, 100});
    const auto upper = node.declare_parameter<std::vector<int64_t>>("hsv_upper", {89, 255, 255});
    const auto kernel = node.declare_parameter<std::vector<int64_t>>("kernel_size", {3, 3});
    const auto shape = node.declare_parameter<int64_t>("kernel_shape", 0);
    const auto iterations = node.declare_parameter<int64_t>("morphology_iterations", 1);
    if (lower.size() != 3 || upper.size() != 3 || kernel.size() != 2 ||
        kernel[0] < 1 || kernel[0] > 255 || kernel[1] < 1 || kernel[1] > 255 ||
        shape < 0 || shape > 2 || iterations < 1 || iterations > 10) {
        throw std::runtime_error("CONFIG_ERROR: invalid array lengths or morphology parameters");
    }
    for (int i = 0; i < 3; ++i) {
        const int limit = i == 0 ? 179 : 255;
        if (lower[i] < 0 || upper[i] > limit || lower[i] > upper[i]) {
            throw std::runtime_error("CONFIG_ERROR: invalid HSV bounds");
        }
        c.hsv_lower[i] = static_cast<double>(lower[i]);
        c.hsv_upper[i] = static_cast<double>(upper[i]);
    }
    c.kernel_size = {static_cast<int>(kernel[0]), static_cast<int>(kernel[1])};
    c.kernel_shape = static_cast<int>(shape);
    c.morphology_iterations = static_cast<int>(iterations);
    std::string reason;
    if (!IsConfigValid(c, &reason)) throw std::runtime_error("CONFIG_ERROR: " + reason);
    return c;
}

inline CameraCalibration ReadCalibration(rclcpp::Node& node) {
    CameraCalibration c;
    const auto width = node.declare_parameter<int64_t>("camera_width", 0);
    const auto height = node.declare_parameter<int64_t>("camera_height", 0);
    const auto k = node.declare_parameter<std::vector<double>>("camera_matrix", std::vector<double>(9, 0.0));
    const auto d = node.declare_parameter<std::vector<double>>("distortion", std::vector<double>{});
    c.version = node.declare_parameter<std::string>("calibration_version", "");
    c.frame_id = node.declare_parameter<std::string>("calibration_frame_id", "");
    c.distortion_model = node.declare_parameter<std::string>("distortion_model", "plumb_bob");
    c.supplied = width != 0 || height != 0 || !c.version.empty() ||
        std::any_of(k.begin(), k.end(), [](double v) { return v != 0.0; }) || !d.empty();
    if (!c.supplied) return c;
    if (width <= 0 || width > 100000 || height <= 0 || height > 100000 || k.size() != 9) {
        throw std::runtime_error("CONFIG_ERROR: invalid calibration dimensions/matrix length");
    }
    c.width = static_cast<int>(width);
    c.height = static_cast<int>(height);
    c.camera_matrix = cv::Mat(3, 3, CV_64F);
    std::copy(k.begin(), k.end(), c.camera_matrix.ptr<double>());
    if (!d.empty()) c.distortion = cv::Mat(d).clone();
    std::string reason;
    if (!IsCalibrationValid(c, &reason)) throw std::runtime_error("CONFIG_ERROR: " + reason);
    return c;
}

inline void CheckCalibrationForImage(const CameraCalibration& c, bool require,
    const cv::Mat& image, const std::string& frame_id) {
    if (require && !c.supplied) throw std::runtime_error("CONFIG_ERROR: matching calibration required");
    if (!c.supplied) return;
    if (image.cols != c.width || image.rows != c.height ||
        (!c.frame_id.empty() && c.frame_id != frame_id)) {
        throw std::runtime_error("CONFIG_ERROR: calibration does not match image resolution/frame_id");
    }
}
