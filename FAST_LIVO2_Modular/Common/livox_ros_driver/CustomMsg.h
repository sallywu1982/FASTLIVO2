// 移植替换: 原ROS1生成头 → 纯POD结构（字段与原版一致, preprocess 零改动）
// 壳层负责把 ROS2 PointCloud2 转成此结构后喂给核心
#pragma once
#include <memory>
#include <vector>
#include <cstdint>
#include <std_msgs/Header.h>
namespace livox_ros_driver {
struct CustomPoint {
    uint32_t offset_time = 0;    // 相对 header.stamp 的纳秒偏移
    float x = 0, y = 0, z = 0;   // 米
    uint8_t reflectivity = 0;
    uint8_t tag = 0;
    uint8_t line = 0;
};
struct CustomMsg {
    std_msgs::Header header;
    uint32_t point_num = 0;      // 使用时须 = points.size()
    std::vector<CustomPoint> points;
    using ConstPtr = std::shared_ptr<const CustomMsg>;
    using Ptr = std::shared_ptr<CustomMsg>;
};
} // namespace livox_ros_driver
