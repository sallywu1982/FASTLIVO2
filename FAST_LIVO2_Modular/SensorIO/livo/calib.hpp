#pragma once
#include <string>
#include <Eigen/Dense>

namespace livo {

// 相机内参 + 畸变（针孔模型）
struct CameraIntrinsics {
    std::string model;
    int width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double k1 = 0, k2 = 0, p1 = 0, p2 = 0;   // 主用四参数(K3已弃用)
    double exposure_delay_s = 0;
};

// 刚体变换（外参）
struct Rigid3d {
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
};

struct ImuCalib {
    int rate_hz = 200;
    double gyro_noise_density = 0, gyro_bias_walk = 0;
    double acc_noise_density = 0, acc_bias_walk = 0;
};

// 整机标定：从 yaml 加载
struct Calib {
    CameraIntrinsics camera;
    Rigid3d lidar_to_imu;
    Eigen::Vector3d cam_euler_deg = Eigen::Vector3d::Zero();  // 相机→雷达 欧拉角
    Eigen::Vector3d cam_translation_m = Eigen::Vector3d::Zero();
    ImuCalib imu;
    double imu_time_offset = 0, img_time_offset = 0;

    static Calib load(const std::string& yaml_path);
};

} // namespace livo
