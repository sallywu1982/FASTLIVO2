#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "data_loaders.h"

namespace livo {
namespace io {

// ─────────────────── UTF-8 / Windows 宽路径安全互转 ───────────────────
std::filesystem::path path_from_str(const std::string& str);
std::string path_to_utf8(const std::filesystem::path& p);
bool has_non_ascii(const std::string& str);

// ─────────────────── 数据集自动发现（优先原始二进制） ───────────────────
struct DatasetPaths {
    std::string lid_dir;     // <ds>/Lidar
    std::string imu_path;    // 优先 Pos/*.dat > Pos/*.imu > Pos/*_IMU.txt
    std::string img_dir;     // <ds>/Image/M（缺省为空，允许纯 LIO 运行）
    std::string mot_file;    // <ds>/Motor/*.mot（缺省为空，固定雷达）
    bool lid_is_raw = false; // true = Lidar/*.lid 走 CalibDecoder.dll 直读
    bool imu_is_raw = false; // true = .dat/.imu 走 CalibDecoder.dll 直读
};

bool discover_dataset_ex(const std::string& ds_root, DatasetPaths& out);

// 自动判断扩展名：.dat / .imu 走 CalibDecoder.dll CD_ReadImuStream；其余走 load_imu_txt
std::vector<ImuSample> load_imu_auto(const std::string& path);

// 兼容中文路径（UTF-8 / Windows ANSI）的图像清单遍历，目录为空或不存在返回空
std::vector<ImageItem> list_images_unicode(const std::string& dir);

// ─────────────────── 原始激光流式直读配置 ───────────────────
struct RawLidarConfig {
    int txt_format = 0;                 // 仅回退 TxtLidReader 时有效 (0/1/2)
    int frame_ms = 96;                  // 切帧周期 ms [20, 2000]
    std::string mot_file;               // 可选电机表 .mot（非空且 use_motor0=true 走电机0°系）
    bool use_motor0 = true;
    double min_dist = 0.05;             // 最小距离 (m)
    double max_dist = 1000.0;           // 最大距离 (m)
    int echo = 0;                       // 回波：0=默认 / 1=首回波 / 2=双回波
    double mount_ang[3] = {-90.0, 0.0, 180.0}; // 雷达→电机设计角 (deg，仅旋转电机生效)
    double res_ang[3]   = {0.0, 0.0, 0.0};     // 雷达→电机标定误差角 (deg)
    double mount_t[3]   = {0.0, -0.019, 0.0};  // 雷达→电机杆臂平移 (m)
    double m2b_ang[3]   = {90.0, 0.0, 0.0};    // 电机0°系→Body 设计角 (BASE ZYX, deg，仅旋转电机生效)
    double m2b_err[3]   = {0.0, 0.0, 0.0};     // 电机0°系→Body 标定误差角 (BASE ZYX, deg)
    double m2b_t[3]     = {0.0, 0.114, 0.005}; // 电机0°系→Body 杆臂平移 (m)
};

// 统一雷达读取器：目录含 *.lid 时后台线程经 CalibDecoder.dll 流式直读并有界队列背压，
// 无 *.lid 时无缝回退 TxtLidReader（保持旧 .txt / Tests/synthetic 行为零变动）。
class UnifiedLidarReader {
public:
    UnifiedLidarReader();
    ~UnifiedLidarReader();

    UnifiedLidarReader(const UnifiedLidarReader&) = delete;
    UnifiedLidarReader& operator=(const UnifiedLidarReader&) = delete;

    void configure(const RawLidarConfig& cfg);
    bool open(const std::string& dir_or_file);
    bool next(LidarFrame& out);
    void close();

    bool is_raw() const;
    const std::vector<std::string>& files() const;
    uint64_t frames() const;
    uint64_t points() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace io
} // namespace livo
