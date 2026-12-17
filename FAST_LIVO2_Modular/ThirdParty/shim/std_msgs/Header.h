// 垫片: std_msgs/Header（依赖仅 time.h）
#pragma once
#include <string>
#include <std_msgs/time.h>
namespace std_msgs {
struct Header {
    Time stamp;
    std::string frame_id;
    uint32_t seq = 0;
};
}
