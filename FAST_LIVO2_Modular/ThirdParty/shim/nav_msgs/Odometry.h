// 垫片: nav_msgs/Odometry（补全 pose/twist 字段）
#pragma once
#include <string>
#include <std_msgs/Header.h>
#include <geometry_msgs/Vector3.h>
namespace nav_msgs {
struct Odometry {
    std_msgs::Header header;
    std::string child_frame_id;
    struct { geometry_msgs::Pose pose; } pose;
    struct { geometry_msgs::Twist twist; } twist;
};
}
