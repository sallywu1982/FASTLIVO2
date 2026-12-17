/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef IMU_PROCESSING_H
#define IMU_PROCESSING_H

#include <Eigen/Eigen>
#include "common_lib.h"
#include <condition_variable>
#include <nav_msgs/Odometry.h>
#include <utils/so3_math.h>
#include <fstream>
inline const bool time_list(PointType &x, PointType &y) { return (x.curvature < y.curvature); }  // 移植: +inline

namespace livo { class IFilter; }

/// *************IMU Process and undistortion
class ImuProcess
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit ImuProcess(livo::IFilter &filter);
  ~ImuProcess();

  void Reset();
  void Reset(double start_timestamp, const sensor_msgs::ImuConstPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4, 4) & T);
  void set_gyr_cov_scale(const V3D &scaler);
  void set_acc_cov_scale(const V3D &scaler);
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  void set_inv_expo_cov(const double &inv_expo);
  void set_imu_init_frame_num(const int &num);
  void set_gyro_bias_init(const V3D &b_g);   // [改动#5配套]
  void detector_update(const sensor_msgs::Imu::ConstPtr &msg);   // [改动#6配套] 静止段检测器逐样本喂入
  void disable_imu();
  void disable_gravity_est();
  void disable_bias_est();
  void disable_exposure_est();
  void Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_);
  void UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out);

  ofstream fout_imu;
  double IMU_mean_acc_norm;
  V3D unbiased_gyr;

  V3D cov_acc;
  V3D cov_gyr;
  V3D cov_bias_gyr;
  V3D cov_bias_acc;
  double cov_inv_expo;
  double first_lidar_time;
  bool imu_time_init = false;
  bool imu_need_init = true;
  M3D Eye3d;
  V3D Zero3d;
  int lidar_type = AVIA;

  // [改动#7] 自动静止选段初始化参数(规格=script_tool/static_detector.py v2; 默认0=旧逻辑)
  int init_mode = 0;                 // 0=前N条盲平均(官方语义) 1=自动静止选段
  double init_th_gyr_std = 0.03;     // ① max轴std(ω) rad/s
  double init_th_acc_dev = 0.02;     // ② mean|‖a‖-g| 单位g(代码内×G_m_s2)
  double init_th_tilt_deg = 0.5;     // ③ 前后半窗加计方向夹角(倾角守卫, bias免疫)
  double init_th_mean_gyr = 0.03;    // ④ ‖mean(ω)‖ 持续转动守卫
  int init_confirm_frame = 1000;     // 5s确认窗(样本数)
  double init_timeout_sec = 30.0;    // 无静止段时回退旧逻辑的超时

private:
  livo::IFilter &filter_;
  void det_evaluate();               // 每20样本评估四判据+状态机(仅初始化期)
  // 检测器状态(环形窗=MAX_INI_COUNT样本)
  std::vector<V3D> det_w, det_a;
  int det_head = 0, det_cnt = 0, det_step = 0, det_streak = 0;
  V3D det_w_sum = V3D::Zero(), det_a_sum = V3D::Zero(), det_w2_sum = V3D::Zero();
  double det_adev_sum = 0, det_t_last = 0, det_wait_t0 = -1;
  double det_latch_t = 0;           // 首次LATCH的数据时刻: 帧结束时刻不早于它的首帧雷达才封盘(按数据时刻判, 与线程快慢无关)
  bool det_latched = false, det_frozen = false, det_in_stretch = false;
  V3D det_snap_acc = V3D::Zero(), det_snap_gyr = V3D::Zero();   // 资格时刻窗快照(仅转换瞬间写)

private:
  void IMU_init(const MeasureGroup &meas, StatesGroup &state, int &N);
  void Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out);
  PointCloudXYZI pcl_wait_proc;
  sensor_msgs::ImuConstPtr last_imu;
  PointCloudXYZI::Ptr cur_pcl_un_;
  vector<Pose6D> IMUpose;
  M3D Lid_rot_to_IMU;
  V3D Lid_offset_to_IMU;
  V3D mean_acc;
  V3D mean_gyr;
  V3D angvel_last;
  V3D acc_s_last;
  double last_prop_end_time = 0.0;
  double time_last_scan;
  int init_iter_num = 1, MAX_INI_COUNT = 20;
  V3D gyro_bias_init = V3D::Zero();   // [改动#5配套]
  bool b_first_frame = true;
  bool imu_en = true;
  bool gravity_est_en = true;
  bool ba_bg_est_en = true;
  bool exposure_estimate_en = true;
};
typedef std::shared_ptr<ImuProcess> ImuProcessPtr;
#endif