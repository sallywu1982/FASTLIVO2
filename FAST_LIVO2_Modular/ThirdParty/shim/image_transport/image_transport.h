// 垫片: image_transport —— 编译桩, 实际图像由壳层处理
#pragma once
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
namespace image_transport {
class Publisher { public: template <typename M> void publish(const M&) const {} };
class Subscriber {};
class ImageTransport {
public:
    explicit ImageTransport(const ros::NodeHandle&) {}
    Publisher advertise(const std::string&, uint32_t) { return Publisher(); }
    template <class F> Subscriber subscribe(const std::string&, uint32_t, F) { return Subscriber(); }
};
}
