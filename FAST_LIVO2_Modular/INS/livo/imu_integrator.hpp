#pragma once
#include <Eigen/Dense>
#include <vector>

namespace livo {

struct ImuSample {
    double t = 0;                       // epoch 秒
    Eigen::Vector3d gyro{0,0,0};        // rad/s
    Eigen::Vector3d acc{0,0,0};         // m/s^2
};

// IMU 航位推算: 顺序喂样本, 输出漂移轨迹(M2 里程碑, 观察IMU单兵作战的极限)
class ImuIntegrator {
public:
    void push(const ImuSample& s);
    bool ready() const { return ready_; }
    double t() const { return last_.t; }
    const Eigen::Vector3d& pos() const { return p_; }
    const Eigen::Vector3d& vel() const { return v_; }
    Eigen::Matrix3d rot() const { return q_.toRotationMatrix(); }
    Eigen::Quaterniond quat() const { return q_; }
    size_t calib_count() const { return buf_.size(); }

private:
    void finish_calib_();
    bool ready_ = false;
    std::vector<ImuSample> buf_;        // 起始静止段: 估计零偏+重力方向
    Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d v_ = Eigen::Vector3d::Zero(), p_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_ = Eigen::Vector3d(0, 0, -9.80665); // 世界系重力
    ImuSample last_;
};

} // namespace livo
