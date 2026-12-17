#include <livo/calib.hpp>
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace livo {

Calib Calib::load(const std::string& path) {
    YAML::Node root = YAML::LoadFile(path);
    if (!root["camera_mid"])
        throw std::runtime_error("标定文件缺少 camera_mid 段: " + path);
    Calib c;

    // 相机内参
    const auto& cam = root["camera_mid"];
    c.camera.model   = cam["model"].as<std::string>();
    c.camera.width   = cam["width"].as<int>();
    c.camera.height  = cam["height"].as<int>();
    c.camera.fx      = cam["fx"].as<double>();
    c.camera.fy      = cam["fy"].as<double>();
    c.camera.cx      = cam["cx"].as<double>();
    c.camera.cy      = cam["cy"].as<double>();
    c.camera.k1      = cam["k1"].as<double>();
    c.camera.k2      = cam["k2"].as<double>();
    c.camera.p1      = cam["p1"].as<double>();
    c.camera.p2      = cam["p2"].as<double>();
    c.camera.exposure_delay_s = cam["exposure_delay_s"].as<double>();

    // 雷达↔IMU 外参
    const auto& l2i = root["lidar_to_imu"];
    auto t = l2i["translation"].as<std::vector<double>>();
    auto r = l2i["rotation"].as<std::vector<double>>();
    c.lidar_to_imu.translation = Eigen::Vector3d(t[0], t[1], t[2]);
    c.lidar_to_imu.rotation =
        Eigen::Matrix3d(Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(r.data()));

    // 相机→雷达（欧拉角形式，Rcl 待轴向确认后展开）
    const auto& c2l = root["camera_to_lidar"];
    c.cam_euler_deg = Eigen::Vector3d(
        c2l["euler_xyz_deg"].as<std::vector<double>>().data());
    c.cam_translation_m = Eigen::Vector3d(
        c2l["translation_m"].as<std::vector<double>>().data());

    // IMU 与时间
    const auto& imu = root["imu"];
    c.imu.rate_hz = imu["rate_hz"].as<int>();
    c.imu.gyro_noise_density = imu["gyro_noise_density"].as<double>();
    c.imu.gyro_bias_walk     = imu["gyro_bias_walk"].as<double>();
    c.imu.acc_noise_density  = imu["acc_noise_density"].as<double>();
    c.imu.acc_bias_walk      = imu["acc_bias_walk"].as<double>();
    c.imu_time_offset = root["time"]["imu_time_offset"].as<double>();
    c.img_time_offset = root["time"]["img_time_offset"].as<double>();
    return c;
}

} // namespace livo
