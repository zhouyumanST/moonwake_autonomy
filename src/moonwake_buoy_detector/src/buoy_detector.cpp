#include "moonwake_buoy_detector/node_config.hpp"
#include "moonwake_buoy_detector/run_output.hpp"
#include <opencv2/highgui.hpp>
#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <memory>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    std::unique_ptr<RunOutput> output;
    try {
        auto node = std::make_shared<rclcpp::Node>("buoy_detector");
        const auto config = ReadDetectionConfig(*node);
        const auto camera = ReadCalibration(*node);
        const bool require_calibration = node->declare_parameter<bool>("require_calibration", false);
        const std::string path = node->declare_parameter<std::string>("video_path", "");
        const std::string frame_id = node->declare_parameter<std::string>("frame_id", "video_camera");
        const bool show = node->declare_parameter<bool>("show_window", false);
        const auto root = node->declare_parameter<std::string>("output_dir", "results/offline");
        const bool save_csv = node->declare_parameter<bool>("save_csv", true);
        const bool save_video = node->declare_parameter<bool>("save_video", true);
        const auto max_frames = node->declare_parameter<int64_t>("max_frames", 0);
        if (max_frames < 0 || frame_id.empty()) throw std::runtime_error("CONFIG_ERROR: invalid max_frames/frame_id");
        if (path.empty()) throw std::runtime_error("INPUT_ERROR: video_path is empty; load detector.yaml");
        cv::VideoCapture cap(path);
        if (!cap.isOpened()) throw std::runtime_error("INPUT_ERROR: cannot open " + path);
        const double fps = cap.get(cv::CAP_PROP_FPS);
        if (!std::isfinite(fps) || fps <= 0 || fps > 1000) throw std::runtime_error("INPUT_ERROR: invalid video FPS");
        output = std::make_unique<RunOutput>(root, save_csv, save_video, fps);
        const double expected_frames = cap.get(cv::CAP_PROP_FRAME_COUNT);
        uint64_t frame_index = 0;
        RCLCPP_INFO(node->get_logger(), "output_dir=%s fps=%.3f", output->directory().c_str(), fps);
        if (!camera.supplied) RCLCPP_WARN(node->get_logger(), "Uncalibrated smoke mode: bearing CSV field remains empty");
        cv::Mat image;
        while (rclcpp::ok() && (max_frames == 0 || frame_index < static_cast<uint64_t>(max_frames))) {
            if (!cap.read(image) || image.empty()) {
                if (frame_index == 0 || expected_frames <= 0 || static_cast<double>(frame_index) < expected_frames - 1) {
                    FrameResult failed;
                    failed.frame = ++frame_index;
                    failed.status = "INPUT_ERROR";
                    failed.frame_id = frame_id;
                    failed.detail = "Video read stopped before a confirmed end";
                    output->Record(failed);
                    std::cerr << "INPUT_ERROR: " << failed.detail << '\n';
                    exit_code = 1;
                }
                break;
            }
            FrameResult result;
            result.frame = ++frame_index;
            result.timestamp_ms = cap.get(cv::CAP_PROP_POS_MSEC);
            result.frame_id = frame_id;
            result.calibration_version = camera.version;
            cv::Mat marked;
            try {
                CheckCalibrationForImage(camera, require_calibration, image, frame_id);
                const auto start = std::chrono::steady_clock::now();
                result.detections = DetectBuoys(image, config);
                if (camera.supplied) AddBearings(result.detections, camera);
                result.processing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                result.status = result.detections.empty() ? "NO_DETECTION" : "DETECTED";
                marked = DrawDetections(image, result.detections);
            } catch (const std::exception& error) {
                result.detail = error.what();
                result.status = result.detail.rfind("CONFIG_ERROR", 0) == 0 ? "CONFIG_ERROR" : "INPUT_ERROR";
                result.detections.clear();
                output->Record(result);
                throw;
            }
            output->Record(result);
            output->WriteVideo(marked);
            if (show) { cv::imshow("marked", marked); if (cv::waitKey(1) == 27) break; }
        }
        if (show) cv::destroyAllWindows();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        exit_code = 1;
    }
    if (output) {
        try { std::cout << output->Finish(); }
        catch (const std::exception& error) { std::cerr << error.what() << '\n'; exit_code = 1; }
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return exit_code;
}
