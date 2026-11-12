#include "moonwake_buoy_detector/node_config.hpp"
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <opencv2/videoio.hpp>
#include <chrono>
#include <iostream>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

class VideoImagePublisher : public rclcpp::Node {
public:
    VideoImagePublisher() : Node("video_image_publisher") {
        const auto path = declare_parameter<std::string>("video_path", "");
        frame_id_ = declare_parameter<std::string>("frame_id", "video_camera");
        loop_ = declare_parameter<bool>("loop_video", false);
        double fps = declare_parameter<double>("publish_fps", 0.0);
        camera_ = ReadCalibration(*this);
        if (path.empty()) throw std::runtime_error("INPUT_ERROR: video_path is empty; load detector.yaml");
        if (frame_id_.empty()) throw std::runtime_error("CONFIG_ERROR: frame_id is empty");
        if (!std::isfinite(fps) || fps < 0 || fps > 120) throw std::runtime_error("CONFIG_ERROR: publish_fps must be 0..120");
        if (!cap_.open(path)) throw std::runtime_error("INPUT_ERROR: cannot open " + path);
        if (fps == 0.0) fps = cap_.get(cv::CAP_PROP_FPS);
        if (!std::isfinite(fps) || fps <= 0 || fps > 120) throw std::runtime_error("CONFIG_ERROR: set a valid publish_fps in (0,120]");
        auto qos = rclcpp::SensorDataQoS();
        qos.keep_last(1);
        publisher_ = create_publisher<sensor_msgs::msg::Image>("/buoy/image_raw", qos);
        camera_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>("/buoy/camera_info", qos);
        source_status_ = create_publisher<std_msgs::msg::String>("/buoy/source_status", rclcpp::QoS(1).transient_local());
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / fps));
        timer_ = create_wall_timer(period, [this]() { PublishFrame(); });
        parameter_guard_ = add_on_set_parameters_callback(
            [](const std::vector<rclcpp::Parameter>&) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = false;
                result.reason = "Parameters are startup-only; edit YAML and restart the node";
                return result;
            });
        RCLCPP_INFO(get_logger(), "video=%s, replay rate=%.3f Hz, frame_id=%s", path.c_str(), fps, frame_id_.c_str());
        RCLCPP_INFO(get_logger(), "header.stamp is replay publication time; original camera acquisition time is unavailable");
    }
private:
    void PublishFrame() {
        try {
            cv::Mat frame;
            RCLCPP_INFO(get_logger(), "TRACE read_begin");
            bool read = cap_.read(frame);
            RCLCPP_INFO(get_logger(), "TRACE read_end");
            if (!read && loop_) {
                if (!cap_.set(cv::CAP_PROP_POS_FRAMES, 0)) throw std::runtime_error("INPUT_ERROR: video cannot rewind");
                read = cap_.read(frame);
            }
            if (!read || frame.empty()) {
                const double expected = cap_.get(cv::CAP_PROP_FRAME_COUNT);
                const bool likely_end = frame_count_ > 0 && expected > 0 &&
                    static_cast<double>(frame_count_) >= expected - 1.0;
                std_msgs::msg::String status;
                status.data = likely_end ? "END_OF_VIDEO" : "INPUT_ERROR: video read stopped before a confirmed end";
                source_status_->publish(status);
                RCLCPP_WARN(get_logger(), "%s", status.data.c_str());
                timer_->cancel();
                return;
            }
            CheckCalibrationForImage(camera_, false, frame, frame_id_);
            ++frame_count_;
            cv_bridge::CvImage image;
            image.header.stamp = now();
            image.header.frame_id = frame_id_;
            image.encoding = "bgr8";
            image.image = frame;
            if (camera_.supplied) {
                sensor_msgs::msg::CameraInfo info;
                info.header = image.header;
                info.width = camera_.width;
                info.height = camera_.height;
                info.distortion_model = camera_.distortion_model;
                std::copy(camera_.camera_matrix.ptr<double>(), camera_.camera_matrix.ptr<double>() + 9, info.k.begin());
                info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
                info.p = {camera_.camera_matrix.at<double>(0, 0), 0.0, camera_.camera_matrix.at<double>(0, 2), 0.0,
                          0.0, camera_.camera_matrix.at<double>(1, 1), camera_.camera_matrix.at<double>(1, 2), 0.0,
                          0.0, 0.0, 1.0, 0.0};
                if (!camera_.distortion.empty()) {
                    info.d.assign(camera_.distortion.ptr<double>(), camera_.distortion.ptr<double>() + camera_.distortion.total());
                }
                camera_publisher_->publish(info);
            }
            RCLCPP_INFO(get_logger(), "TRACE publish_begin");
            publisher_->publish(*image.toImageMsg());
            RCLCPP_INFO(get_logger(), "TRACE publish_end");
        } catch (const std::exception& error) {
            std_msgs::msg::String status;
            status.data = error.what();
            source_status_->publish(status);
            RCLCPP_ERROR(get_logger(), "%s", error.what());
            timer_->cancel();
        }
    }
    cv::VideoCapture cap_;
    std::string frame_id_;
    bool loop_ = false;
    uint64_t frame_count_ = 0;
    CameraCalibration camera_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_status_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try { rclcpp::spin(std::make_shared<VideoImagePublisher>()); }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; exit_code = 1; }
    if (rclcpp::ok()) rclcpp::shutdown();
    return exit_code;
}
