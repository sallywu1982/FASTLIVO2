#pragma once
#include <string>

namespace livo {

// 把单份 ROS1 风格 yaml 展平灌入 ros::NodeHandle::store()（前缀如 "laserMapping/"）
void load_ros_params(const std::string &yaml_path, const std::string &prefix);

// 清空全局参数仓库（单元测试隔离用）
void clear_ros_params();

// 三层配置描述：base_defaults → device → preset(mode/scene) → run 显式覆写 → 可选 camera
struct LayeredConfigSpec {
    std::string base_path;          // Layer 1：底座默认（为空时自动按相邻目录查找 base_defaults.yaml）
    std::string device_path;        // Layer 2：单机硬件档案（含相机内参 + 外参 + 电机标定）
    std::string run_path;           // Layer 3：日常任务配置（含 preset 与少量专家覆写）
    std::string legacy_params_path; // 兼容旧版 --params
    std::string legacy_camera_path; // 兼容旧版 --camera
};

// 按三层覆盖顺序加载参数（纯旧版 --params/--camera 路径行为与原版完全一致）
void load_layered_params(const LayeredConfigSpec &spec, const std::string &prefix);

// 将当前合并后生效的全部参数导出为可读 YAML 快照（便于事后复盘与复现）
bool save_effective_params(const std::string &out_yaml_path, const std::string &prefix);

} // namespace livo
