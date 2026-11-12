#include "moonwake_buoy_detector/buoy_detection.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>

namespace {
bool Fail(std::string* reason, const std::string& text) {
    if (reason) *reason = text;
    return false;
}
}

bool IsConfigValid(const DetectionConfig& c, std::string* reason) {
    if (!std::isfinite(c.min_area) || c.min_area < 0.0 ||
        !std::isfinite(c.max_ratio) || c.max_ratio <= 0.0) {
        return Fail(reason, "min_area must be finite and >= 0; max_ratio must be finite and > 0");
    }
    for (int i = 0; i < 3; ++i) {
        const double limit = i == 0 ? 179.0 : 255.0;
        if (!std::isfinite(c.hsv_lower[i]) || !std::isfinite(c.hsv_upper[i]) ||
            c.hsv_lower[i] < 0.0 || c.hsv_upper[i] > limit ||
            c.hsv_lower[i] > c.hsv_upper[i]) {
            return Fail(reason, "invalid HSV limits");
        }
    }
    if (c.kernel_size.width < 1 || c.kernel_size.width > 255 ||
        c.kernel_size.height < 1 || c.kernel_size.height > 255 ||
        c.kernel_shape < 0 || c.kernel_shape > 2 ||
        c.morphology_iterations < 1 || c.morphology_iterations > 10) {
        return Fail(reason, "kernel dimensions must be 1..255, shape 0..2, iterations 1..10");
    }
    return true;
}

bool IsCalibrationValid(const CameraCalibration& c, std::string* reason) {
    if (!c.supplied || c.width <= 0 || c.height <= 0 || c.version.empty()) {
        return Fail(reason, "calibration needs dimensions and a version/source");
    }
    if (c.camera_matrix.rows != 3 || c.camera_matrix.cols != 3 ||
        c.camera_matrix.type() != CV_64FC1 || !cv::checkRange(c.camera_matrix) ||
        c.camera_matrix.at<double>(0, 0) <= 0 || c.camera_matrix.at<double>(1, 1) <= 0 ||
        std::abs(c.camera_matrix.at<double>(2, 2) - 1.0) > 1e-9 ||
        std::abs(c.camera_matrix.at<double>(0, 1)) > 1e-9 ||
        std::abs(c.camera_matrix.at<double>(1, 0)) > 1e-9 ||
        std::abs(c.camera_matrix.at<double>(2, 0)) > 1e-9 ||
        std::abs(c.camera_matrix.at<double>(2, 1)) > 1e-9) {
        return Fail(reason, "invalid pinhole camera matrix");
    }
    const auto n = c.distortion.total();
    if (c.distortion_model != "plumb_bob" && c.distortion_model != "rational_polynomial") {
        return Fail(reason, "only plumb_bob/rational_polynomial distortion supported");
    }
    if (!c.distortion.empty() && (c.distortion.type() != CV_64FC1 ||
        !cv::checkRange(c.distortion) || (n != 4 && n != 5 && n != 8 && n != 12 && n != 14))) {
        return Fail(reason, "distortion must contain 0, 4, 5, 8, 12 or 14 finite values");
    }
    return true;
}

std::vector<Detection> DetectBuoys(const cv::Mat& image,
    const DetectionConfig& config, cv::Mat* final_mask) {
    std::string reason;
    if (!IsConfigValid(config, &reason)) throw std::invalid_argument("CONFIG_ERROR: " + reason);
    if (image.empty() || image.type() != CV_8UC3) {
        throw std::invalid_argument("INPUT_ERROR: detector expects a nonempty CV_8UC3 BGR image");
    }
    cv::Mat hsv, mask, opened, closed;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, config.hsv_lower, config.hsv_upper, mask);
    const cv::Mat kernel = cv::getStructuringElement(config.kernel_shape, config.kernel_size);
    if (config.enable_open) {
    cv::morphologyEx(
        mask, opened, cv::MORPH_OPEN, kernel,
        {-1, -1}, config.morphology_iterations);
    } 
    else {
        opened = mask;
    }
    cv::morphologyEx(opened, closed, cv::MORPH_CLOSE, kernel, {-1, -1}, config.morphology_iterations);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(closed, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<Detection> detections;
    for (const auto& contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < config.min_area) continue;
        const cv::Rect box = cv::boundingRect(contour);
        if (static_cast<double>(box.width) / box.height > config.max_ratio) continue;
        Detection detection;
        detection.box = box;
        detection.area = area;
        detection.center_x = box.x + box.width / 2.0;
        detection.center_y = box.y + box.height / 2.0;
        detection.quality = area / static_cast<double>(box.area());
        detections.push_back(detection);
    }
    if (final_mask) *final_mask = closed;
    return detections;
}

void AddBearings(std::vector<Detection>& detections, const CameraCalibration& camera) {
    std::string reason;
    if (!IsCalibrationValid(camera, &reason)) throw std::invalid_argument("CONFIG_ERROR: " + reason);
    if (detections.empty()) return;
    std::vector<cv::Point2d> pixels, normalized;
    for (const auto& d : detections) pixels.emplace_back(d.center_x, d.center_y);
    cv::undistortPoints(pixels, normalized, camera.camera_matrix, camera.distortion);
    for (std::size_t i = 0; i < detections.size(); ++i) {
        if (!std::isfinite(normalized[i].x)) throw std::runtime_error("CONFIG_ERROR: undistortion failed");
        detections[i].bearing_deg = std::atan2(normalized[i].x, 1.0) * 180.0 / CV_PI;
        detections[i].bearing_valid = true;
    }
}

cv::Mat DrawDetections(const cv::Mat& image, const std::vector<Detection>& detections) {
    cv::Mat marked = image.clone();
    for (const auto& d : detections) {
        cv::rectangle(marked, d.box, {0, 0, 255}, 2);
        cv::circle(marked, {cvRound(d.center_x), cvRound(d.center_y)}, 2, {0, 0, 255}, -1);
    }
    return marked;
}
