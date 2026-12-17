#pragma once
#include <vector>
#include <std_msgs/Header.h>
#include <geometry_msgs/Vector3.h>
namespace nav_msgs {
struct Path { std_msgs::Header header; std::vector<geometry_msgs::PoseStamped> poses; };
}
