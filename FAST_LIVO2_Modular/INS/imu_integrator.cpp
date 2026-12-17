#include <livo/imu_integrator.hpp>
#include <ros/console.h>   // 垫片日志宏

namespace livo {
static constexpr size_t CALIB_N = 200;   // 前1秒(200Hz)静止段

void ImuIntegrator::push(const ImuSample& s) {
    if (!ready_) {
        buf_.push_back(s);
        if (buf_.size() >= CALIB_N) finish_calib_();
        return;
    }
    const double dt = s.t - last_.t;
    if (dt <= 0 || dt > 0.1) { last_ = s; return; }   // 异常间隔跳过
    const Eigen::Vector3d w  = s.gyro - gyro_bias_;
    const Eigen::Vector3d w0 = last_.gyro - gyro_bias_;
    const Eigen::Vector3d a0 = last_.acc;
    const Eigen::Vector3d a1 = s.acc;
    // 中点积分: 旋转
    const Eigen::Vector3d dw = 0.5 * (w0 + w) * dt;
    const double ang = dw.norm();
    Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
    if (ang > 1e-12) dq = Eigen::Quaterniond(Eigen::AngleAxisd(ang, dw / ang));
    const Eigen::Quaterniond q_old = q_;
    q_ = (q_ * dq).normalized();
    // 中点积分: 速度/位置 (比力转到世界系, 减重力; 用各自时刻的姿态)
    const Eigen::Vector3d f0 = q_old * a0;
    const Eigen::Vector3d f1 = q_ * a1;
    const Eigen::Vector3d acc_world = 0.5 * (f0 + f1) + gravity_;
    p_ += v_ * dt + 0.5 * acc_world * dt * dt;
    v_ += acc_world * dt;
    last_ = s;
}

void ImuIntegrator::finish_calib_() {
    Eigen::Vector3d g = Eigen::Vector3d::Zero(), w = Eigen::Vector3d::Zero();
    for (auto& s : buf_) { g += s.acc; w += s.gyro; }
    g /= double(buf_.size()); w /= double(buf_.size());
    ROS_INFO("IMU 标定完成: |g|=%.3f m/s^2 (应≈9.81), 陀螺零偏=(%.5f,%.5f,%.5f)",
             g.norm(), w.x(), w.y(), w.z());
    // 世界系 = 初始传感器系; 初始姿态把重力对齐到 -Z
    Eigen::Vector3d gz = g.normalized();               // 传感器系里的"上"方向
    Eigen::Matrix3d R0 = Eigen::Quaterniond::FromTwoVectors(gz, Eigen::Vector3d::UnitZ())
                             .toRotationMatrix();
    q_ = Eigen::Quaterniond(R0);
    // ★标定即真理: 用实测重力幅值(而非教科书9.80665)——本机加速度计刻度偏0.8%,
    //   差值若不消除会以恒定假加速度积分成灾难性漂移(M2实测教训)
    gravity_ = Eigen::Vector3d(0, 0, -g.norm());
    gyro_bias_ = w;
    last_ = buf_.back();
    ready_ = true;
}

} // namespace livo
