// 垫片: visualization_msgs/Marker（仅满足可视化代码编译; 移植版不发ROS可视化）
#pragma once
#include <string>
#include <vector>
#include <std_msgs/Header.h>
#include <ros/ros.h>
#include <geometry_msgs/Vector3.h>
namespace visualization_msgs {
struct Marker {
    enum { ARROW=0, CUBE=1, SPHERE=2, CYLINDER=3, LINE_STRIP=4, LINE_LIST=5,
           CUBE_LIST=6, SPHERE_LIST=7, POINTS=8, TEXT_VIEW_FACING=9, MESH_RESOURCE=10,
           TRIANGLE_LIST=11 };
    enum { ADD=0, MODIFY=0, DELETE=2, DELETEALL=3 };
    std_msgs::Header header;
    std::string ns; int32_t id=0, type=0, action=0;
    geometry_msgs::Pose pose;
    geometry_msgs::Vector3 scale;
    geometry_msgs::ColorRGBA color;
    ros::Duration lifetime;
    bool frame_locked = false;
    std::vector<geometry_msgs::Point> points;
    std::vector<geometry_msgs::ColorRGBA> colors;
};
}
