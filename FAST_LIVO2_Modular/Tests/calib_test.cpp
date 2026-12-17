// 里程碑1：核心库独立读取标定文件并打印 —— 证明"零ROS依赖"的纯C++链路可用
#include <livo/calib.hpp>
#include <cstdio>

int main(int argc, char** argv) {
    const std::string path = argc > 1 ? argv[1]
        : "/home/dadahu/FAST-LIVO2/config/device_26076410.yaml";
    auto c = livo::Calib::load(path);

    printf("═══ livo_core 标定加载成功: %s ═══\n", path.c_str());
    printf("相机  : %s %dx%d  fx=%.2f fy=%.2f cx=%.2f cy=%.2f\n",
           c.camera.model.c_str(), c.camera.width, c.camera.height,
           c.camera.fx, c.camera.fy, c.camera.cx, c.camera.cy);
    printf("畸变  : k1=%.5f k2=%.5f p1=%.5f p2=%.5f (K3已弃用)\n",
           c.camera.k1, c.camera.k2, c.camera.p1, c.camera.p2);
    printf("雷达→IMU: T=(%.3f,%.3f,%.3f) R=单位阵? %s\n",
           c.lidar_to_imu.translation.x(), c.lidar_to_imu.translation.y(),
           c.lidar_to_imu.translation.z(),
           c.lidar_to_imu.rotation.isIdentity(1e-9) ? "是" : "否");
    printf("相机→雷达: euler=(%.3f°,%.3f°,%.3f°) T=(%.4f,%.4f,%.4f)m [Rcl待轴向确认]\n",
           c.cam_euler_deg.x(), c.cam_euler_deg.y(), c.cam_euler_deg.z(),
           c.cam_translation_m.x(), c.cam_translation_m.y(), c.cam_translation_m.z());
    printf("IMU  : %dHz, 陀螺噪声=%.4f, 加计噪声=%.3f\n",
           c.imu.rate_hz, c.imu.gyro_noise_density, c.imu.acc_noise_density);
    printf("时间 : imu_off=%.3f img_off=%.3f s\n", c.imu_time_offset, c.img_time_offset);
    return 0;
}
