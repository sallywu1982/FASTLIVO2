// 垫片: cv_bridge —— 真转换(shim Image → cv::Mat)
#pragma once
#include <memory>
#include <string>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/Image.h>
#include <std_msgs/Header.h>
namespace sensor_msgs { namespace image_encodings {
    inline const char* BGR8="bgr8", *RGB8="rgb8", *MONO8="mono8", *BGRA8="bgra8", *RGBA8="rgba8";
}}
namespace cv_bridge {
struct CvImage {
    std_msgs::Header header; std::string encoding; cv::Mat image;
    template <typename M> void toImageMsg(M&) const {}
    sensor_msgs::Image::Ptr toImageMsg() const { return std::make_shared<sensor_msgs::Image>(); }
};
using CvImagePtr = std::shared_ptr<CvImage>;
using CvImageConstPtr = std::shared_ptr<const CvImage>;
template <typename M> CvImagePtr toCvCopy(const M &m, const std::string &) {
    auto p = std::make_shared<CvImage>();
    p->header = m->header;
    p->encoding = m->encoding;
    int type = (m->encoding == "bgr8" || m->encoding == "rgb8") ? CV_8UC3 : CV_8UC1;
    p->image = cv::Mat(m->height, m->width, type,
                       const_cast<uint8_t*>(m->data.data()), m->step).clone();
    return p;
}
template <typename M> CvImageConstPtr toCvShare(const M &m, const std::string &e) {
    return toCvCopy(m, e);
}
}
