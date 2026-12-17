#include <std_msgs/Header.h>
// 垫片: 替代 ROS1 geometry_msgs/Vector3
#pragma once
namespace geometry_msgs {
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Quaternion { double x = 0, y = 0, z = 0, w = 1; };
}
namespace geometry_msgs {
struct Pose { Vector3 position; Quaternion orientation; };
struct Point { double x=0, y=0, z=0; };
struct ColorRGBA { double r=0, g=0, b=0, a=1; };
}
namespace geometry_msgs {
struct PoseStamped { std_msgs::Header header; Pose pose; };
struct Twist { Vector3 linear, angular; };
}
