// 叶子头: 时间类型(无任何依赖, 打破 Vector3↔ros 环)
#pragma once
#include <cstdint>
namespace std_msgs {
struct Time {
    uint32_t sec = 0, nsec = 0;
    double toSec() const { return sec + nsec * 1e-9; }
    static Time fromSec(double t) {
        Time r; r.sec = uint32_t(t); r.nsec = uint32_t((t - r.sec) * 1e9); return r;
    }
};
}
