// 垫片: ros/ros.h 最终版 —— 参数仓库(yaml真值, 相对名=laserMapping/私有命名空间)
#pragma once
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>
#include <tf/transform_datatypes.h>
#include <std_msgs/time.h>

namespace ros {

class Duration {
public:
    double sec = 0;
    Duration(double s = 0) : sec(s) {}
    operator double() const { return sec; }
    bool sleep() const {
        std::this_thread::sleep_for(std::chrono::duration<double>(sec));
        return true;
    }
};

struct Time : std_msgs::Time {
    using std_msgs::Time::Time;
    static Time now() { return Time(); }
};

class Rate {
public:
    Rate(double) {}
    bool sleep() { std::this_thread::sleep_for(std::chrono::milliseconds(2)); return true; }
};

class Subscriber {};
struct TimerEvent {};
class Timer { public: void stop() {} };
class Publisher { public: template <typename M> void publish(const M&) const {} };
inline void spinOnce() {}
// [winport阶段2] 可控退出: 离线runner喂完数据后 ros::shutdown() →
// run()循环退出 → savePCD()存尾段地图(在线壳lio_node从不调shutdown, 行为不变)
inline bool g_shutdown = false;
inline bool ok() { return !g_shutdown; }
inline void shutdown() { g_shutdown = true; }

class NodeHandle {
public:
    // 参数仓库: 加载器把 yaml 展平存这里
    static std::map<std::string, std::string> &store() {
        static std::map<std::string, std::string> s;
        return s;
    }
    // ROS1 语义: 相对参数名在节点私有命名空间(laserMapping/)下解析
    static std::map<std::string, std::string>::iterator store_find(const std::string &name) {
        auto &s = store();
        if (!name.empty() && name[0] == '/') return s.find(name.substr(1));
        auto it = s.find(name);
        if (it != s.end()) return it;
        return s.find("laserMapping/" + name);
    }

    template <typename T>
    bool param(const std::string &name, T &var, const T &def) const {
        var = def;
        auto it = store_find(name);
        if (it != store().end()) {
            if constexpr (std::is_same_v<T, bool>)
                var = (it->second == "true" || it->second == "1" || it->second == "True");
            else { std::istringstream iss(it->second); iss >> var; }
        }
        return true;
    }
    template <typename T> T param(const std::string &name, const T &def) const {
        T v = def; param(name, v, def); return v;
    }

    Publisher advertise(const std::string&, uint32_t, uint32_t) { return Publisher(); }
    template <typename M> Publisher advertise(const std::string&, uint32_t) { return Publisher(); }
    template <class C, typename... Args>
    Subscriber subscribe(const std::string&, uint32_t, void (C::*)(Args...), C*) { return Subscriber(); }
    template <class C>
    Timer createTimer(double, void (C::*)(const TimerEvent&), C*) { return Timer(); }

    bool getParam(const std::string &n, std::string &v) const {
        auto it = store_find(n);
        if (it != store().end()) { v = it->second; return true; }
        v.clear(); return false;
    }
    bool getParam(const std::string &n, double &v) const { return param(n, v, 0.0); }
    bool getParam(const std::string &n, int &v) const { return param(n, v, 0); }
    bool getParam(const std::string &n, bool &v) const { return param(n, v, false); }
};

namespace param {
    template <typename T> bool get(const std::string &name, T &v) {
        auto it = NodeHandle::store_find(name);
        if (it == NodeHandle::store().end()) return false;
        std::istringstream iss(it->second);
        iss >> v;
        return true;
    }
    inline bool get(const std::string &name, std::string &v) {
        auto it = NodeHandle::store_find(name);
        if (it == NodeHandle::store().end()) return false;
        v = it->second;
        return true;
    }
    inline bool has(const std::string &name) {
        return NodeHandle::store_find(name) != NodeHandle::store().end();
    }
}

// ---- vector 参数特化("[a,b,c]" 解析) ----
template <typename Elem>
static bool parse_vec_common(const std::string &name, std::vector<Elem> &var,
                             const std::vector<Elem> &def) {
    var = def;
    auto it = NodeHandle::store_find(name);
    if (it == NodeHandle::store().end()) return true;
    std::string s = it->second;
    s.erase(std::remove(s.begin(), s.end(), '['), s.end());
    s.erase(std::remove(s.begin(), s.end(), ']'), s.end());
    std::replace(s.begin(), s.end(), ',', ' ');
    std::istringstream iss(s);
    var.clear();
    Elem x;
    while (iss >> x) var.push_back(x);
    return true;
}
template <>
inline bool NodeHandle::param<std::vector<double>>(const std::string &name,
        std::vector<double> &var, const std::vector<double> &def) const {
    return parse_vec_common(name, var, def);
}
template <>
inline bool NodeHandle::param<std::vector<int>>(const std::string &name,
        std::vector<int> &var, const std::vector<int> &def) const {
    return parse_vec_common(name, var, def);
}

} // namespace ros
