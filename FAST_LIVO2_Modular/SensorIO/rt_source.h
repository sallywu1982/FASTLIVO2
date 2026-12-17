// rt_source.h —— [rt层] 可插拔传感器数据源接口
// 设计定位: 实时解算程序(realtime_runner)与"数据从哪来"解耦:
//   file  → FileReplaySource: 落盘数据集按墙钟节流回放(模拟在线到达序, 联调/回归用)
//   sdk   → DeviceSourceStub(预留): 采集端SDK回调直接喂入(接口确定后实现)
//   net   → DeviceSourceStub(预留): 网络流(UDP/TCP自定义协议)收包解析后喂入
// 数据契约(与算法回调一致, 参见 replay_runner.cpp 喂入lambda与 data_loaders.h):
//   IMU   t=epoch秒, 陀螺 rad/s, 加计 m/s²; 三流时间同源
//   雷达  ts_ns=epoch纳秒帧头, 每点 (x,y,z)米 + refl + offset_ns(相对帧头, 去畸变用)
//   图像  t=epoch秒(曝光时刻), BGR
// 线程模型: run()在调用线程阻塞泵数据(≈数据时长), 回调内只做投递(算法侧加锁入buffer);
//   源不得依赖解算进度做流控(旧replay_runner背压闸门与IMU初始化互锁即死锁根源,
//   见 FAST_LIVO2_HU/文件夹整理说明_2026-10-21.md §7) —— 实时流控一律以墙钟为准。
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

namespace livo_rt {

// ───────────── 中性样本类型(源产出, 与垫片消息解耦) ─────────────
struct ImuSample {
    double t = 0;                     // epoch秒
    float gx = 0, gy = 0, gz = 0;     // rad/s
    float ax = 0, ay = 0, az = 0;     // m/s²
};

struct LidarPointMsg {
    float x = 0, y = 0, z = 0;        // 米(雷达txt系)
    uint8_t refl = 0;
    uint32_t offset_ns = 0;           // 相对帧头纳秒
};

struct LidarFrameMsg {
    uint64_t ts_ns = 0;               // 帧头 epoch纳秒
    std::vector<LidarPointMsg> pts;
};

struct ImageMsg {
    double t = 0;                     // epoch秒(曝光时刻)
    cv::Mat bgr;                      // 解码后的BGR图(源负责解码)
};

// ───────────── 投递出口(runner绑到 LIVMapper 三个cbk) ─────────────
using ImuSink   = std::function<void(const ImuSample&)>;
using LidarSink = std::function<void(const LidarFrameMsg&)>;
using ImageSink = std::function<void(const ImageMsg&)>;

struct SinkSet {
    ImuSink imu;
    LidarSink lidar;
    ImageSink img;
};

// 运行统计(监控线程读取, 源线程写入, 简单标量竞态可接受——与buffer.size()同判)
struct SourceStats {
    long n_imu = 0, n_lid = 0, n_img = 0;   // 已喂
    long drop_lid = 0, drop_img = 0;        // 源侧/策略侧丢弃(喂不动或超限)
    double t_data_cur = 0;                  // 当前喂到的数据时刻(epoch秒)
    double t_wall_start = 0;                // 首条喂入墙钟(steady时钟秒)
    double t_data_start = 0;                // 数据首时刻(epoch秒)
    bool done = false;                      // 数据耗尽
};

// ───────────── 源接口 ─────────────
class ISensorSource {
public:
    virtual ~ISensorSource() = default;
    virtual const char* name() const = 0;
    // 阻塞泵: 三路按数据时间归并喂入sinks, 直到数据耗尽或should_stop()返回true。
    // 返回0=数据耗尽正常结束; 1=被stop请求中止; 负数=初始化失败(数据集不合规等)。
    virtual int run(const SinkSet& sinks, const std::function<bool()>& should_stop) = 0;
    // 统计口(监控线程周期读)
    virtual const SourceStats& stats() const = 0;
};

} // namespace livo_rt
