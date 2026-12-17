#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace livo {

struct SceneAdaptConfig {
    double min_leaf = 0.03;          // 室内极细降采样下限（米）
    double max_leaf = 0.20;          // 室外降采样上限（米）
    double leaf_range_scale = 0.009; // leaf ≈ 0.009 * r50（4m→0.036m，6m→0.054m，20m→0.18m）
    double min_max_range = 25.0;     // 室内玻璃噪点裁剪下限（米）
    double max_max_range = 120.0;    // 室外远建筑保留上限（米）
    double max_range_mult = 2.5;     // max_range ≈ 2.5 * r90
    double base_img_cov = 1000.0;    // 激光约束充分时的保守视觉权重
    double deg_img_cov = 150.0;      // 激光退化时的强势视觉权重
    double deg_ratio_low = 0.02;     // 严重退化阈值（法向 Gram 矩阵最小/最大特征值比）
    double deg_ratio_high = 0.10;    // 约束充分阈值
    double ema_alpha = 0.15;         // 指数滑动平均系数（防单帧突变抖动）
};

struct SceneAdaptState {
    double r50 = 0.0;
    double r90 = 0.0;
    double leaf = 0.05;
    double max_range = 0.0;
    double deg_ratio = 1.0;
    double img_point_cov = 1000.0;
    bool initialized = false;
    bool deg_initialized = false;
};

// 雷达测距与法向退化驱动的场景自适应器（纯数学无依赖，便于单测验证）
class SceneAdapter {
public:
    void configure(const SceneAdaptConfig &cfg) {
        cfg_ = cfg;
        state_.img_point_cov = cfg_.base_img_cov;
    }

    const SceneAdaptState &state() const { return state_; }

    // 首帧建图前根据中位测距 r50 自动定档根体素尺寸（避免中途改哈希键导致地图断层）
    static double selectInitVoxelSize(double r50_m) {
        if (r50_m < 8.0) return 0.2;
        if (r50_m < 20.0) return 0.5;
        return 1.0;
    }

    // 距离自适应平面度门槛（近处室内严格 0.0025，远处室外放宽到 0.008）
    static double adaptivePlaneThreshold(double point_range_m,
                                         double base_near = 0.0025,
                                         double far_val = 0.008) {
        if (far_val <= base_near) return base_near;
        const double t = std::clamp((point_range_m - 8.0) / 17.0, 0.0, 1.0);
        return base_near + t * (far_val - base_near);
    }

    // 依据单帧点云距离分布更新降采样体素 leaf（含 PCL VoxelGrid 溢出保护）与 max_range
    void updateFromRanges(const std::vector<float> &ranges, float max_axis_span, double blind) {
        std::vector<float> valid;
        valid.reserve(ranges.size());
        const float b = static_cast<float>(blind);
        for (float r : ranges) {
            if (std::isfinite(r) && r > b) valid.push_back(r);
        }
        if (valid.size() < 16) return;

        const size_t idx50 = valid.size() / 2;
        const size_t idx90 = (valid.size() * 9) / 10;
        std::nth_element(valid.begin(), valid.begin() + static_cast<std::ptrdiff_t>(idx50), valid.end());
        const double cur50 = static_cast<double>(valid[idx50]);
        std::nth_element(valid.begin() + static_cast<std::ptrdiff_t>(idx50),
                         valid.begin() + static_cast<std::ptrdiff_t>(idx90), valid.end());
        const double cur90 = static_cast<double>(valid[idx90]);

        if (!state_.initialized) {
            state_.r50 = cur50;
            state_.r90 = cur90;
            state_.initialized = true;
        } else {
            const double a = cfg_.ema_alpha;
            state_.r50 = (1.0 - a) * state_.r50 + a * cur50;
            state_.r90 = (1.0 - a) * state_.r90 + a * cur90;
        }

        double leaf = std::clamp(cfg_.leaf_range_scale * state_.r50, cfg_.min_leaf, cfg_.max_leaf);
        // 防 PCL VoxelGrid 32 位索引溢出（单轴格子数上限压在 1000 以内，1000^3 < INT32_MAX）
        if (max_axis_span > 0.0f && (static_cast<double>(max_axis_span) / leaf) > 1000.0) {
            leaf = std::max(leaf, static_cast<double>(max_axis_span) / 1000.0);
        }
        state_.leaf = leaf;
        state_.max_range = std::clamp(cfg_.max_range_mult * state_.r90,
                                      cfg_.min_max_range, cfg_.max_max_range);
    }

    // 依据本帧激光匹配平面法向 Gram 矩阵的特征值比动态调整视觉权重 img_point_cov
    void updateFromNormals(const Eigen::Matrix3d &normal_gram, std::size_t match_count) {
        double raw_ratio = 0.0;
        if (match_count >= 80) {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(normal_gram);
            if (es.info() == Eigen::Success) {
                const Eigen::Vector3d ev = es.eigenvalues();
                if (ev[2] > 1e-6) {
                    raw_ratio = std::max(0.0, ev[0] / ev[2]);
                }
            }
        }
        if (!state_.deg_initialized) {
            state_.deg_ratio = raw_ratio;
            state_.deg_initialized = true;
        } else {
            const double a = cfg_.ema_alpha;
            state_.deg_ratio = (1.0 - a) * state_.deg_ratio + a * raw_ratio;
        }

        const double span = std::max(1e-6, cfg_.deg_ratio_high - cfg_.deg_ratio_low);
        const double t = std::clamp((state_.deg_ratio - cfg_.deg_ratio_low) / span, 0.0, 1.0);
        state_.img_point_cov = cfg_.deg_img_cov + t * (cfg_.base_img_cov - cfg_.deg_img_cov);
    }

private:
    SceneAdaptConfig cfg_;
    SceneAdaptState state_;
};

} // namespace livo
