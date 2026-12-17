#pragma once
#include <memory>
#include <vector>
#include <string>
#include <std_msgs/Header.h>
namespace sensor_msgs {
struct Image {
    std_msgs::Header header;
    uint32_t height=0, width=0, step=0;
    std::string encoding;
    bool is_bigendian=false;
    std::vector<uint8_t> data;
    using ConstPtr = std::shared_ptr<const Image>;
    using Ptr = std::shared_ptr<Image>;
};
using ImageConstPtr = std::shared_ptr<const Image>;
}
