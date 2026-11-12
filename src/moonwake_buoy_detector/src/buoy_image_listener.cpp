#include "moonwake_buoy_detector/node_config.hpp"
#include "moonwake_buoy_detector/run_output.hpp"
#include "moonwake_buoy_detector/msg/buoy_detections.hpp"
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/highgui.hpp>
#include <chrono>
#include <iostream>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

using ResultMessage = moonwake_buoy_detector::msg::BuoyDetections;

class ListenerNode : public rclcpp::Node {
public:
    ListenerNode() : Node("buoy_image_listener") {
        auto qos = rclcpp::SensorDataQoS();
        qos.keep_last(1);
        result_publisher_ = create_publisher<ResultMessage>("/buoy/detections", 10);
        debug_publisher_ = create_publisher<sensor_msgs::msg::Image>("/buoy/debug_image", qos);
        mask_publisher_ = create_publisher<sensor_msgs::msg::Image>("/buoy/mask", qos);
        try {
            config_ = ReadDetectionConfig(*this);
            camera_ = ReadCalibration(*this);
            require_calibration_ = declare_parameter<bool>("require_calibration", false);
            max_age_ms_ = declare_parameter<double>("max_age_ms", 2000.0);
            future_tolerance_ms_ = declare_parameter<double>("future_tolerance_ms", 100.0);
            publish_debug_ = declare_parameter<bool>("publish_debug", false);
            publish_mask_ = declare_parameter<bool>("publish_mask", false);
            show_window_ = declare_parameter<bool>("show_window", false);
            const auto root = declare_parameter<std::string>("output_dir", "results/live");
            const bool save_csv = declare_parameter<bool>("save_csv", true);
            const bool save_video = declare_parameter<bool>("save_video", true);
            const double fps = declare_parameter<double>("output_fps", 30.0);
            if (!std::isfinite(max_age_ms_) || max_age_ms_ <= 0 ||
                !std::isfinite(future_tolerance_ms_) || future_tolerance_ms_ < 0) {
                throw std::runtime_error("CONFIG_ERROR: invalid age thresholds");
            }
            output_ = std::make_unique<RunOutput>(root, save_csv, save_video, fps);
            RCLCPP_INFO(get_logger(), "output_dir=%s", output_->directory().c_str());
            if (!camera_.supplied) {
                RCLCPP_WARN(get_logger(), "No calibration loaded. bearing_valid=false until a matching CameraInfo arrives.");
            }
        } catch (const std::exception& error) {
            config_error_ = error.what();
            RCLCPP_ERROR(get_logger(), "CONFIG_ERROR: %s", error.what());
        }
        parameter_guard_ = add_on_set_parameters_callback(
            [](const std::vector<rclcpp::Parameter>&) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = false;
                result.reason = "Parameters are startup-only; edit YAML and restart the node";
                return result;
            });
        subscriber_ = create_subscription<sensor_msgs::msg::Image>("/buoy/image_raw", qos,
            [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { OnImage(msg); });
        camera_subscriber_ = create_subscription<sensor_msgs::msg::CameraInfo>("/buoy/camera_info", qos,
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { OnCameraInfo(msg); });
        last_arrival_ = std::chrono::steady_clock::now();
        watchdog_ = create_wall_timer(std::chrono::milliseconds(200), [this]() { CheckSilence(); });
    }
    void Finish() {
        if (output_) std::cout << output_->Finish();
        if (show_window_) cv::destroyAllWindows();
    }
private:
    void OnCameraInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        CameraCalibration camera;
        camera.supplied = true;
        camera.width = static_cast<int>(msg->width);
        camera.height = static_cast<int>(msg->height);
        camera.frame_id = msg->header.frame_id;
        camera.version = "CameraInfo:" + camera.frame_id;
        camera.distortion_model = msg->distortion_model;
        camera.camera_matrix = cv::Mat(3, 3, CV_64F);
        std::copy(msg->k.begin(), msg->k.end(), camera.camera_matrix.ptr<double>());
        if (!msg->d.empty()) camera.distortion = cv::Mat(msg->d).clone();
        std::string reason;
        if (!IsCalibrationValid(camera, &reason)) {
            camera_error_ = reason;
            return;
        }
        camera_ = camera;
        camera_error_.clear();
    }
    void OnImage(sensor_msgs::msg::Image::ConstSharedPtr msg) {
        last_arrival_ = std::chrono::steady_clock::now();
        last_header_ = msg->header;
        silence_reported_ = false;
        FrameResult result;
        result.frame = ++frame_count_;
        result.timestamp_ms = static_cast<double>(msg->header.stamp.sec) * 1000.0 + msg->header.stamp.nanosec / 1e6;
        result.frame_id = msg->header.frame_id;
        result.calibration_version = camera_.version;
        cv::Mat marked, mask;
        auto start = std::chrono::steady_clock::now();
        try {
            if (!config_error_.empty()) throw std::runtime_error("CONFIG_ERROR: " + config_error_);
            if (!camera_error_.empty()) throw std::runtime_error("CONFIG_ERROR: " + camera_error_);
            if (msg->header.frame_id.empty() ||
                (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)) {
                throw std::runtime_error("INPUT_ERROR: image needs stamp and frame_id");
            }
            result.age_ms = (now() - rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())).seconds() * 1000.0;
            if (result.age_ms < -future_tolerance_ms_) throw std::runtime_error("INPUT_ERROR: image stamp is in the future; check clocks");
            if (result.age_ms > max_age_ms_) throw std::runtime_error("INPUT_STALE: image too old");
            const auto image = cv_bridge::toCvShare(msg, "bgr8");
            if (image->image.empty()) throw std::runtime_error("INPUT_ERROR: empty image");
            CheckCalibrationForImage(camera_, require_calibration_, image->image, result.frame_id);
            start = std::chrono::steady_clock::now();
            result.detections = DetectBuoys(image->image, config_, publish_mask_ ? &mask : nullptr);
            if (camera_.supplied) AddBearings(result.detections, camera_);
            result.processing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            result.status = result.detections.empty() ? "NO_DETECTION" : "DETECTED";
            marked = DrawDetections(image->image, result.detections);
            result.age_ms = (now() - rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())).seconds() * 1000.0;
            if (result.age_ms > max_age_ms_) throw std::runtime_error("INPUT_STALE: result exceeded age limit before output");
        } catch (const std::exception& error) {
            const std::string text = error.what();
            result.status = text.rfind("CONFIG_ERROR", 0) == 0 ? "CONFIG_ERROR" :
                (text.rfind("INPUT_STALE", 0) == 0 ? "INPUT_STALE" : "INPUT_ERROR");
            result.detail = text;
            result.detections.clear();
            marked.release();
            mask.release();
            result.processing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        }
        Emit(result, msg->header, msg->width, msg->height);
        try {
            if (!marked.empty()) {
                if (output_) output_->WriteVideo(marked);
                if (publish_debug_) debug_publisher_->publish(*cv_bridge::CvImage(msg->header, "bgr8", marked).toImageMsg());
                if (show_window_) { cv::imshow("marked", marked); if (cv::waitKey(1) == 27) rclcpp::shutdown(); }
            }
            if (publish_mask_ && !mask.empty()) mask_publisher_->publish(*cv_bridge::CvImage(msg->header, "mono8", mask).toImageMsg());
        } catch (const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "OUTPUT_ERROR: %s", error.what());
            rclcpp::shutdown();
        }
    }
    void Emit(const FrameResult& r, const std_msgs::msg::Header& header, uint32_t width, uint32_t height) {
        ResultMessage message;
        message.header = header;
        message.status = r.status;
        message.detail = r.detail;
        message.event = r.event;
        message.frame_index = r.frame;
        message.image_width = width;
        message.image_height = height;
        message.calibration_version = r.calibration_version;
        message.processing_ms = r.processing_ms;
        message.age_ms = r.age_ms;
        for (const auto& d : r.detections) {
            moonwake_buoy_detector::msg::BuoyCandidate item;
            item.class_name = d.class_name;
            item.x = d.box.x; item.y = d.box.y;
            item.width = d.box.width; item.height = d.box.height;
            item.center_x = d.center_x; item.center_y = d.center_y;
            item.area_px2 = d.area; item.quality = d.quality;
            item.bearing_valid = d.bearing_valid; item.bearing_deg = d.bearing_deg;
            message.candidates.push_back(item);
        }
        result_publisher_->publish(message);
        if (output_) {
            try { output_->Record(r); }
            catch (const std::exception& error) { RCLCPP_ERROR(get_logger(), "OUTPUT_ERROR: %s", error.what()); rclcpp::shutdown(); }
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "frame=%lu status=%s count=%zu processing=%.3f ms age=%.3f ms %s",
            static_cast<unsigned long>(r.frame), r.status.c_str(), r.detections.size(), r.processing_ms, r.age_ms, r.detail.c_str());
    }
    void CheckSilence() {
        const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - last_arrival_).count();
        if (elapsed <= max_age_ms_ || silence_reported_) return;
        FrameResult result;
        result.frame = frame_count_;
        result.frame_id = last_header_.frame_id;
        result.timestamp_ms = last_header_.stamp.sec * 1000.0 + last_header_.stamp.nanosec / 1e6;
        result.event = "watchdog";
        result.status = config_error_.empty() ? "INPUT_STALE" : "CONFIG_ERROR";
        result.detail = config_error_.empty() ? "No new image received within max_age_ms; candidates cleared" : config_error_;
        if (frame_count_ > 0) result.age_ms = (now() - rclcpp::Time(last_header_.stamp, get_clock()->get_clock_type())).seconds() * 1000.0;
        Emit(result, last_header_, 0, 0);
        silence_reported_ = true;
    }
    DetectionConfig config_;
    CameraCalibration camera_;
    std::unique_ptr<RunOutput> output_;
    bool require_calibration_ = false, publish_debug_ = false, publish_mask_ = false, show_window_ = false;
    bool silence_reported_ = false;
    double max_age_ms_ = 2000.0, future_tolerance_ms_ = 100.0;
    uint64_t frame_count_ = 0;
    std::string config_error_, camera_error_;
    std_msgs::msg::Header last_header_;
    std::chrono::steady_clock::time_point last_arrival_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_subscriber_;
    rclcpp::Publisher<ResultMessage>::SharedPtr result_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_publisher_, mask_publisher_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
    rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    std::shared_ptr<ListenerNode> node;
    try { node = std::make_shared<ListenerNode>(); rclcpp::spin(node); }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; exit_code = 1; }
    if (node) {
        try { node->Finish(); }
        catch (const std::exception& error) { std::cerr << error.what() << '\n'; exit_code = 1; }
    }
    node.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
    return exit_code;
}
