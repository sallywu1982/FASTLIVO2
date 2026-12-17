/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "MeasurementQueue.h"

namespace livo {

void MeasurementQueue::pushCloud(double time, PointCloudXYZI::Ptr cloud)
{
    if (!cloud || cloud->empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (time < lastScan_) {
        ROS_ERROR("lidar loop back, clear buffer");
        scans_.clear();
    }
    scans_.push_back({time, std::move(cloud)});
    lastScan_ = time;
}

bool MeasurementQueue::pushImu(const sensor_msgs::Imu::ConstPtr& sample)
{
    const double time = sample->header.stamp.toSec();
    std::lock_guard<std::mutex> lock(mutex_);
    if (time < lastImu_) {
        ROS_ERROR("imu loop back, offset: %lf", lastImu_ - time);
        return false;
    }
    imu_.push_back(sample);
    lastImu_ = time;
    return true;
}

void MeasurementQueue::pushImage(double time, const cv::Mat& image)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (lastScan_ < 0 || time - lastImage_ < 0.02 || image.empty()) return;
    frames_.push_back({time, image});
    lastImage_ = time;
}

QueueSizes MeasurementQueue::sizes() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return {imu_.size(), scans_.size(), frames_.size()};
}

double MeasurementQueue::lastLidarTime() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lastScan_;
}

bool MeasurementQueue::next(SLAM_MODE mode, double exposureDelay, LidarMeasureGroup& out)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (scans_.empty() || (mode != ONLY_LO && imu_.empty()) ||
        (mode == LIVO && frames_.empty())) return false;

    MeasureGroup m;
    if (mode == LIVO && out.lio_vio_flg == LIO) {
        // Same effective timestamp as the preceding LiDAR correction.
        // No IMU samples may be consumed a second time.
        m.vio_time = frames_.front().time + exposureDelay;
        m.lio_time = out.last_lio_update_time;
        m.img = frames_.front().image;
        frames_.pop_front();
        out.lio_vio_flg = VIO;
    } else if (mode == LIVO) {
        if (out.last_lio_update_time < 0) out.last_lio_update_time = scans_.front().time;
        m.lio_time = frames_.front().time + exposureDelay;
        if (m.lio_time < out.last_lio_update_time + 0.00001) {
            frames_.pop_front();
            return false;
        }
        const auto& tail = scans_.back();
        const double coverage = tail.time + tail.cloud->points.back().curvature / 1000.0;
        if (m.lio_time > coverage || m.lio_time > lastImu_) return false;
        while (!imu_.empty() && imu_.front()->header.stamp.toSec() <= m.lio_time) {
            if (imu_.front()->header.stamp.toSec() > out.last_lio_update_time)
                m.imu.push_back(imu_.front());
            imu_.pop_front();
        }

        // A scan straddling the image time contributes to two adjacent groups.
        *out.pcl_proc_cur = *out.pcl_proc_next;
        PointCloudXYZI().swap(*out.pcl_proc_next);
        while (!scans_.empty() && scans_.front().time <= m.lio_time) {
            const auto& scan = scans_.front();
            const float split = (m.lio_time - scan.time) * 1000.0f;
            for (auto point : scan.cloud->points) {
                if (point.curvature < split) {
                    point.curvature += (scan.time - out.last_lio_update_time) * 1000.0f;
                    out.pcl_proc_cur->points.push_back(point);
                } else {
                    point.curvature += (scan.time - m.lio_time) * 1000.0f;
                    out.pcl_proc_next->points.push_back(point);
                }
            }
            scans_.pop_front();
        }
        out.lio_vio_flg = LIO;
    } else {
        const auto& scan = scans_.front();
        if (mode == ONLY_LIO && out.last_lio_update_time < 0) out.last_lio_update_time = scan.time;
        if (mode == ONLY_LIO && scan.cloud->size() <= 1) {
            scans_.pop_front();
            return false;
        }
        m.lio_time = scan.time + scan.cloud->points.back().curvature / 1000.0;
        if (mode == ONLY_LIO && lastImu_ < m.lio_time) return false;
        out.lidar_frame_beg_time = scan.time;
        out.lidar_frame_end_time = m.lio_time;
        out.lidar = scan.cloud;
        if (mode == ONLY_LIO) {
            out.pcl_proc_cur = scan.cloud;
            while (!imu_.empty() && imu_.front()->header.stamp.toSec() <= m.lio_time) {
                m.imu.push_back(imu_.front());
                imu_.pop_front();
            }
        }
        scans_.pop_front();
        out.lio_vio_flg = mode == ONLY_LO ? LO : LIO;
    }
    // Process2 consumes only the current group. Do not accumulate an entire
    // recording of IMU samples in LIO-only mode.
    out.measures.clear();
    out.measures.push_back(std::move(m));
    return true;
}
} // namespace livo
