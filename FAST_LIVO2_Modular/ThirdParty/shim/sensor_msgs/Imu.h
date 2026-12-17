// 垫片: 替代 ROS1 sensor_msgs/Imu —— 只实现 FAST-LIVO2 用到的字段
#pragma once
#include <memory>
#include <std_msgs/Header.h>
#include <geometry_msgs/Vector3.h>
namespace sensor_msgs {
struct Imu {
    std_msgs::Header header;
    geometry_msgs::Vector3 angular_velocity;
    geometry_msgs::Vector3 linear_acceleration;
    geometry_msgs::Quaternion orientation;
    using ConstPtr = std::shared_ptr<const Imu>;
    using Ptr = std::shared_ptr<Imu>;
};
using ImuConstPtr = std::shared_ptr<const Imu>;
}
