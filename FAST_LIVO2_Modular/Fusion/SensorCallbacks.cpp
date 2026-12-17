/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "LIVMapper.h"

void LIVMapper::standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  if (!lidar_en) return;
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  p_pre->process(msg, cloud);
  inputs_.pushCloud(msg->header.stamp.toSec() + lidar_time_offset, cloud);
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg)
{
  if (!lidar_en) return;
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  p_pre->process(msg, cloud);
  inputs_.pushCloud(msg->header.stamp.toSec(), cloud);
}

void LIVMapper::imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in)
{
  if (!imu_en) return;
  auto msg = std::make_shared<sensor_msgs::Imu>(*msg_in);
  double time = msg->header.stamp.toSec() - imu_time_offset;
  msg->header.stamp = ros::Time().fromSec(time);
  // Collect stationary samples before the first scan as in the device port.
  if (initializing_) {
    std::lock_guard<std::mutex> lock(initMutex_);
    p_imu->detector_update(msg);
  }
  const double lidarTime = inputs_.lastLidarTime();
  if (lidarTime < 0.0) return;
  if (ros_driver_fix_en) {
    time += std::round(lidarTime - time);
    msg->header.stamp = ros::Time().fromSec(time);
  } else if (std::abs(lidarTime - time) > 0.5) {
    ROS_WARN("IMU and LiDAR not synced! delta time: %lf", lidarTime - time);
  }
  if (!inputs_.pushImu(msg)) return;
  if (imu_prop_enable) {
    std::lock_guard<std::mutex> lock(mtx_buffer_imu_prop);
    if (!initializing_) prop_imu_buffer.push_back(*msg);
    newest_imu = *msg;
    new_imu = true;
  }
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::ImageConstPtr &msg)
{
  return cv_bridge::toCvCopy(msg, "bgr8")->image;
}

void LIVMapper::img_cbk(const sensor_msgs::ImageConstPtr &msg)
{
  if (!img_en || (hilti_en && ++hiltiFrame_ % 4 != 0)) return;
  inputs_.pushImage(msg->header.stamp.toSec() + img_time_offset, getImageFromMsg(msg));
}
