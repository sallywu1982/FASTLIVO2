#pragma once
#include "common_lib.h"
#include <deque>
#include <mutex>

namespace livo {
struct QueueSizes {
    std::size_t imu, lidar, images;
};

// All sensor timestamps are seconds on the same time axis. The lidar point
// curvature field carries the time offset in milliseconds.
class MeasurementQueue {
public:
    void pushCloud(double time, PointCloudXYZI::Ptr cloud);
    bool pushImu(const sensor_msgs::Imu::ConstPtr& sample);
    void pushImage(double time, const cv::Mat& image);
    bool next(SLAM_MODE mode, double exposureDelay, LidarMeasureGroup& out);
    QueueSizes sizes() const;
    double lastLidarTime() const;

private:
    struct Scan { double time; PointCloudXYZI::Ptr cloud; };
    struct Frame { double time; cv::Mat image; };
    std::deque<Scan> scans_;
    std::deque<Frame> frames_;
    std::deque<sensor_msgs::Imu::ConstPtr> imu_;
    mutable std::mutex mutex_;
    double lastScan_ = -1.0, lastImage_ = -1.0, lastImu_ = -1.0;
};
} // namespace livo
