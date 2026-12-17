// 垫片: sensor_msgs/PointCloud2 最小骨架（仅满足 preprocess 编译；运行时走 CustomMsg 路径）
#pragma once
#include <memory>
#include <vector>
#include <std_msgs/Header.h>
namespace sensor_msgs {
struct PointField { std::string name; uint32_t offset=0, datatype=0, count=1; };
struct PointCloud2 {
    std_msgs::Header header;
    uint32_t height=0, width=0, point_step=0, row_step=0;
    bool is_bigendian=false, is_dense=false;
    std::vector<PointField> fields;
    std::vector<uint8_t> data;
    using ConstPtr = std::shared_ptr<const PointCloud2>;
};
struct PointCloud { using ConstPtr = std::shared_ptr<const PointCloud>; };
}
