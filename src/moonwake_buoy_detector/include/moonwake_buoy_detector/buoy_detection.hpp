#pragma once
#include <opencv2/core.hpp>
#include <string>
#include <vector>

struct Detection {
    cv::Rect box;
    double center_x = 0.0;
    double center_y = 0.0;
    double area = 0.0;
    std::string class_name = "green_buoy";
    double quality = 0.0;  // Contour area / bounding-box area, not a probability.
    bool bearing_valid = false;
    double bearing_deg = 0.0;
};

struct DetectionConfig {
    double min_area = 100.0;
    double max_ratio = 3.0;
    cv::Scalar hsv_lower{34, 50, 100};
    cv::Scalar hsv_upper{89, 255, 255};
    cv::Size kernel_size{3, 3};
    int kernel_shape = 0;
    int morphology_iterations = 1;
    bool enable_open = true;
};

struct CameraCalibration {
    int width = 0;
    int height = 0;
    cv::Mat camera_matrix;
    cv::Mat distortion;
    std::string frame_id;
    std::string version;
    std::string distortion_model = "plumb_bob";
    bool supplied = false;
};

bool IsConfigValid(const DetectionConfig& config, std::string* reason = nullptr);
bool IsCalibrationValid(const CameraCalibration& camera, std::string* reason = nullptr);
std::vector<Detection> DetectBuoys(const cv::Mat& image,
    const DetectionConfig& config, cv::Mat* final_mask = nullptr);
void AddBearings(std::vector<Detection>& detections, const CameraCalibration& camera);
cv::Mat DrawDetections(const cv::Mat& image, const std::vector<Detection>& detections);
