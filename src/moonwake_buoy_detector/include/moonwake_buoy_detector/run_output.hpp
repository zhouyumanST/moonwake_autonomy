#pragma once
#include "moonwake_buoy_detector/buoy_detection.hpp"
#include <opencv2/videoio.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>

struct FrameResult {
    uint64_t frame = 0;
    double timestamp_ms = 0.0;
    std::string frame_id;
    std::string status;
    std::string detail;
    std::string event = "frame";
    std::string calibration_version;
    double processing_ms = 0.0;
    double age_ms = std::numeric_limits<double>::quiet_NaN();
    std::vector<Detection> detections;
};

inline std::string CsvText(const std::string& value) {
    std::string escaped = "\"";
    for (char c : value) { if (c == '"') escaped += '"'; escaped += c; }
    return escaped + '"';
}

class RunOutput {
public:
    RunOutput(const std::string& root, bool save_csv, bool save_video, double fps)
        : save_video_(save_video), fps_(fps) {
        if (root.empty()) throw std::runtime_error("CONFIG_ERROR: output_dir is empty");
        if (!std::isfinite(fps) || fps <= 0 || fps > 1000) {
            throw std::runtime_error("CONFIG_ERROR: output_fps must be in (0, 1000]");
        }
        const auto now = std::chrono::system_clock::now();
        const std::time_t time = std::chrono::system_clock::to_time_t(now);
        std::ostringstream name;
        name << "run_" << std::put_time(std::localtime(&time), "%Y%m%d_%H%M%S");
        std::filesystem::create_directories(root);
        for (int suffix = 0; ; ++suffix) {
            directory_ = std::filesystem::path(root) / (name.str() + "_" + std::to_string(suffix));
            if (std::filesystem::create_directory(directory_)) break;
        }
        if (save_csv) {
            csv_.open(directory_ / "detections.csv");
            if (!csv_) throw std::runtime_error("OUTPUT_ERROR: cannot open CSV");
            csv_.exceptions(std::ios::badbit | std::ios::failbit);
            csv_ << std::setprecision(15);
            csv_ << "frame,timestamp_ms,status,count,x,y,width,height,center_x,center_y,area_px2,"
                    "bearing_deg,processing_ms,frame_id,class_name,quality,age_ms,event,detail,calibration_version\n";
        }
    }
    std::string directory() const { return directory_.string(); }
    void Record(const FrameResult& r) {
        if (r.event == "frame") {
            ++frames_;
            if (r.status == "DETECTED") ++detected_;
            else if (r.status == "NO_DETECTION") ++empty_;
            else ++errors_;
            if (r.status == "DETECTED" || r.status == "NO_DETECTION") times_.push_back(r.processing_ms);
        } else ++watchdog_events_;
        if (!csv_.is_open()) return;
        const std::size_t rows = std::max<std::size_t>(1, r.detections.size());
        for (std::size_t i = 0; i < rows; ++i) {
            csv_ << r.frame << ',' << r.timestamp_ms << ',' << r.status << ',' << r.detections.size() << ',';
            const Detection* d = r.detections.empty() ? nullptr : &r.detections[i];
            if (d) {
                csv_ << d->box.x << ',' << d->box.y << ',' << d->box.width << ',' << d->box.height << ','
                     << d->center_x << ',' << d->center_y << ',' << d->area << ',';
                if (d->bearing_valid) csv_ << d->bearing_deg;
                csv_ << ',';
            } else csv_ << ",,,,,,,,";  // 8 empty target fields, following the count separator.
            csv_ << r.processing_ms << ',' << CsvText(r.frame_id) << ',';
            if (d) csv_ << CsvText(d->class_name);
            csv_ << ',';
            if (d) csv_ << d->quality;
            csv_ << ',';
            if (std::isfinite(r.age_ms)) csv_ << r.age_ms;
            csv_ << ',' << r.event << ',' << CsvText(r.detail) << ',' << CsvText(r.calibration_version) << '\n';
        }
    }
    void WriteVideo(const cv::Mat& marked) {
        if (!save_video_) return;
        if (!writer_.isOpened()) {
            video_size_ = marked.size();
            if (!writer_.open((directory_ / "marked.avi").string(),
                cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps_, video_size_)) {
                throw std::runtime_error("OUTPUT_ERROR: cannot open MJPG marked.avi");
            }
        }
        if (marked.size() != video_size_) throw std::runtime_error("OUTPUT_ERROR: frame size changed during video export");
        writer_.write(marked);
    }
    std::string Finish() {
        if (finished_) return summary_;
        writer_.release();
        if (csv_.is_open()) { csv_.flush(); csv_.close(); }
        std::sort(times_.begin(), times_.end());
        double average = 0.0, p95 = 0.0;
        if (!times_.empty()) {
            average = std::accumulate(times_.begin(), times_.end(), 0.0) / times_.size();
            const auto rank = static_cast<std::size_t>(std::ceil(0.95 * times_.size()));
            p95 = times_[rank - 1];
        }
        std::ostringstream text;
        text << "frame_count: " << frames_ << "\ndetected_frame_count: " << detected_
             << "\nno_detection_frame_count: " << empty_ << "\nerror_frame_count: " << errors_
             << "\nwatchdog_event_count: " << watchdog_events_ << "\ntimed_frame_count: " << times_.size()
             << "\naverage_processing_ms: " << average << "\np95_processing_ms: " << p95
             << "\noutput_dir: " << directory_.string() << '\n';
        summary_ = text.str();
        std::ofstream summary(directory_ / "summary.txt");
        if (!(summary << summary_)) throw std::runtime_error("OUTPUT_ERROR: cannot write summary");
        finished_ = true;
        return summary_;
    }
private:
    bool save_video_ = false, finished_ = false;
    double fps_;
    cv::Size video_size_;
    std::filesystem::path directory_;
    std::ofstream csv_;
    cv::VideoWriter writer_;
    std::vector<double> times_;
    uint64_t frames_ = 0, detected_ = 0, empty_ = 0, errors_ = 0, watchdog_events_ = 0;
    std::string summary_;
};
