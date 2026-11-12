#include "moonwake_buoy_detector/buoy_detection.hpp"
#include "moonwake_buoy_detector/run_output.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <limits>

void Check(bool condition, const std::string& text) {
    if (!condition) throw std::runtime_error("FAIL: " + text);
    std::cout << "PASS " << text << '\n';
}
int main() {
    try {
        DetectionConfig config;
        Check(IsConfigValid(config), "default configuration");
        auto invalid = config;
        invalid.min_area = std::numeric_limits<double>::quiet_NaN();
        Check(!IsConfigValid(invalid), "reject NaN threshold");
        invalid = config; invalid.hsv_lower[0] = 180;
        Check(!IsConfigValid(invalid), "reject invalid HSV range");
        invalid = config; invalid.kernel_size = {0, 3};
        Check(!IsConfigValid(invalid), "reject zero kernel");
        cv::Mat empty_scene(120, 160, CV_8UC3, cv::Scalar(140, 70, 20));
        Check(DetectBuoys(empty_scene, config).empty(), "no-target scene");
        cv::Mat scene = empty_scene.clone();
        cv::rectangle(scene, {60, 40, 40, 30}, {0, 220, 0}, -1);
        cv::rectangle(scene, {15, 95, 120, 10}, {0, 220, 0}, -1);
        const auto before = scene.clone();
        cv::Mat mask;
        auto detections = DetectBuoys(scene, config, &mask);
        Check(detections.size() == 1, "one buoy; reject thin reflection-like region");
        Check(detections[0].box == cv::Rect(60, 40, 40, 30), "original pixel box");
        Check(detections[0].center_x == 80 && detections[0].center_y == 55, "box center");
        Check(detections[0].quality >= 0 && detections[0].quality <= 1, "bounded geometric quality");
        Check(cv::norm(scene, before, cv::NORM_INF) == 0, "detector preserves input");
        Check(mask.type() == CV_8UC1 && mask.size() == scene.size(), "debug mask size and type");
        bool rejected = false;
        try { DetectBuoys(cv::Mat(), config); } catch (const std::invalid_argument&) { rejected = true; }
        Check(rejected, "empty image is INPUT_ERROR");
        rejected = false;
        try { DetectBuoys(cv::Mat(5, 5, CV_8UC1), config); } catch (const std::invalid_argument&) { rejected = true; }
        Check(rejected, "unsupported format is INPUT_ERROR");
        const auto again = DetectBuoys(scene, config);
        Check(again.size() == detections.size() && again[0].box == detections[0].box && again[0].area == detections[0].area,
              "same image and configuration produce same geometry");
        CameraCalibration camera;
        camera.supplied = true; camera.width = 160; camera.height = 120;
        camera.version = "synthetic-test-only";
        camera.camera_matrix = (cv::Mat_<double>(3, 3) << 100, 0, 70, 0, 100, 60, 0, 0, 1);
        Check(IsCalibrationValid(camera), "synthetic pinhole calibration");
        AddBearings(detections, camera);
        Check(std::abs(detections[0].bearing_deg - std::atan2(10.0, 100.0) * 180 / CV_PI) < 1e-6,
              "bearing from known synthetic calibration");
        const auto root = std::filesystem::temp_directory_path() / "moonwake_core_smoke";
        RunOutput output(root.string(), true, true, 10.0);
        FrameResult result;
        result.frame = 1; result.status = "DETECTED"; result.detections = detections;
        result.processing_ms = 3.0; result.frame_id = "test_camera";
        output.Record(result); output.WriteVideo(DrawDetections(scene, detections));
        result.frame = 2; result.status = "NO_DETECTION"; result.detections.clear(); result.processing_ms = 5.0;
        output.Record(result); output.WriteVideo(empty_scene);
        result.frame = 3; result.status = "INPUT_ERROR"; result.detail = "bad,\"quoted\" format";
        output.Record(result);
        const auto summary = output.Finish();
        Check(summary.find("frame_count: 3") != std::string::npos && summary.find("error_frame_count: 1") != std::string::npos,
              "success/empty/error frame summary");
        Check(summary.find("average_processing_ms: 4") != std::string::npos && summary.find("p95_processing_ms: 5") != std::string::npos,
              "mean and nearest-rank P95 exclude failed frames");
        cv::VideoCapture playback(output.directory() + "/marked.avi");
        cv::Mat played;
        Check(playback.read(played) && played.size() == scene.size(), "annotated video plays");
        Check(playback.read(played), "no-target frame preserved in video");
        std::ifstream csv(output.directory() + "/detections.csv");
        std::string line; int lines = 0;
        while (std::getline(csv, line)) ++lines;
        Check(lines == 4, "CSV includes detection, no-target and error rows");
        std::cout << "SMOKE_OUTPUT=" << output.directory() << '\n';
        // Three synthetic connectivity cases, explicitly not competition evidence.
        std::filesystem::create_directories(root / "synthetic_scenes");
        cv::imwrite((root / "synthetic_scenes/no_target.png").string(), empty_scene);
        cv::imwrite((root / "synthetic_scenes/target_and_reflection.png").string(), scene);
        cv::Mat occluded = scene.clone();
        cv::rectangle(occluded, {60, 40, 40, 25}, {255, 255, 255}, -1);
        cv::imwrite((root / "synthetic_scenes/occluded.png").string(), occluded);
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
