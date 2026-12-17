// 垫片: pcl_conversions —— 本移植只用 CustomMsg(Livox)路径, 
#include <cstring>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/Image.h>
// PointCloud2 转换路径由壳层(ROS2侧有真pcl_conversions)完成
#pragma once
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <ros/ros.h>
#include <tf/transform_datatypes.h>
#include <stdexcept>
namespace pcl {
template <typename PointT>
void fromROSMsg(const sensor_msgs::PointCloud2&, pcl::PointCloud<PointT>&) {
    throw std::runtime_error("port: pcl::fromROSMsg 不可用(应由壳层完成转换)");
}
inline void mat_to_image(const cv::Mat&, sensor_msgs::Image&) {}   // 图像发布由壳层负责
template <typename PointT>
void toROSMsg(const pcl::PointCloud<PointT> &cloud, sensor_msgs::PointCloud2 &msg) {
    // 最小实现: x,y,z,intensity → 供算法内部回读(字段顺序与壳层解析一致)
    msg.height = 1;
    msg.width = uint32_t(cloud.size());
    msg.point_step = 16;
    msg.row_step = msg.point_step * msg.width;
    msg.fields.resize(4);
    const char *names[4] = {"x", "y", "z", "intensity"};
    for (int i = 0; i < 4; i++) {
        msg.fields[i].name = names[i];
        msg.fields[i].offset = uint32_t(4 * i);
        msg.fields[i].datatype = 7;   // FLOAT32
        msg.fields[i].count = 1;
    }
    msg.data.resize(msg.row_step);
    uint8_t *dst = msg.data.data();
    for (const auto &p : cloud.points) {
        // 点型前16字节 = x,y,z,第4浮点(intensity或rgb) —— 布局对两种点型均成立
        if constexpr (sizeof(PointT) >= 16)
            std::memcpy(dst, &p, 16);
        else
            std::memset(dst, 0, 16);
        dst += 16;
    }
}
}
