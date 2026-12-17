// file_replay_source.h —— [rt层] 文件数据集的墙钟节流回放源
// 与离线 replay_runner 的本质区别:
//   replay_runner: 全速喂入+以"解算进度"为闸的背压 → 曾与IMU初始化互锁死锁(整理说明§7)
//   本源:           以墙钟节流喂入(到达序=真实设备), 完全不看解算进度 → 结构性无死锁;
//                   解算跟不上时由 runner 的丢帧策略+监控暴露(实时性是否达标一目了然)
// 用法: speed=1.0 即1x实时联调; speed=4 压力测试(仍墙钟节流, 内存有界);
//       speed<=0 拒绝(离线不限速请用 replay_runner, 语义不同不混用)
#pragma once
#include <atomic>
#include <string>

#include "calib_stream_loader.h"
#include "rt_source.h"

namespace livo_rt {

class FileReplaySource : public ISensorSource {
public:
    struct Config {
        std::string ds_root;      // 数据集根(<ds>/Lidar + Pos/(*.dat|*.imu|*_IMU.txt) [+ Image/M] [+ Motor/*.mot])
        double speed = 1.0;       // 回放倍速(>0; 1.0=实时)
        int lidar_txt_format = 0; // 预处理参数原样透传(0/1/2, 仅.txt回退有效)
        int lidar_frame_ms = 96;  // EKF吃雷达帧周期ms(改动#15, 透传 UnifiedLidarReader)
        livo::io::RawLidarConfig raw_lidar; // 可选原始直读参数(电机外参/距离过滤等)
    };

    explicit FileReplaySource(Config cfg) : cfg_(std::move(cfg)) {}
    const char* name() const override { return "file"; }
    int run(const SinkSet& sinks, const std::function<bool()>& should_stop) override;
    const SourceStats& stats() const override { return stats_; }

private:
    Config cfg_;
    SourceStats stats_;
};

} // namespace livo_rt
