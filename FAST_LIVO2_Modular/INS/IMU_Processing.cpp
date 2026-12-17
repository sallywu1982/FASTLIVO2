/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "IMU_Processing.h"
#include "IFilter.h"
#include "Prediction.h"

ImuProcess::ImuProcess(livo::IFilter &filter)
    : Eye3d(M3D::Identity()), Zero3d(0, 0, 0), filter_(filter)
{
  init_iter_num = 1;
  cov_acc = V3D(0.1, 0.1, 0.1);
  cov_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_acc = V3D(0.1, 0.1, 0.1);
  cov_inv_expo = 0.2;
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  acc_s_last = Zero3d;
  Lid_offset_to_IMU = Zero3d;
  Lid_rot_to_IMU = Eye3d;
  last_imu.reset(new sensor_msgs::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
  ROS_WARN("Reset ImuProcess");
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  imu_need_init = true;
  init_iter_num = 1;
  IMUpose.clear();
  last_imu.reset(new sensor_msgs::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::disable_imu()
{
  cout << "IMU Disabled !!!!!" << endl;
  imu_en = false;
  imu_need_init = false;
}

void ImuProcess::disable_gravity_est()
{
  cout << "Online Gravity Estimation Disabled !!!!!" << endl;
  gravity_est_en = false;
}

void ImuProcess::disable_bias_est()
{
  cout << "Bias Estimation Disabled !!!!!" << endl;
  ba_bg_est_en = false;
}

void ImuProcess::disable_exposure_est()
{
  cout << "Online Time Offset Estimation Disabled !!!!!" << endl;
  exposure_estimate_en = false;
}

void ImuProcess::set_extrinsic(const MD(4, 4) & T)
{
  Lid_offset_to_IMU = T.block<3, 1>(0, 3);
  Lid_rot_to_IMU = T.block<3, 3>(0, 0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU = rot;
}

void ImuProcess::set_gyr_cov_scale(const V3D &scaler) { cov_gyr = scaler; }

void ImuProcess::set_acc_cov_scale(const V3D &scaler) { cov_acc = scaler; }

void ImuProcess::set_gyr_bias_cov(const V3D &b_g) { cov_bias_gyr = b_g; }

void ImuProcess::set_inv_expo_cov(const double &inv_expo) { cov_inv_expo = inv_expo; }

void ImuProcess::set_acc_bias_cov(const V3D &b_a) { cov_bias_acc = b_a; }

void ImuProcess::set_imu_init_frame_num(const int &num) { MAX_INI_COUNT = num; }

// ─── [改动#6/#7] 静止段检测器(规格=script_tool/static_detector.py v2) ───
// 逐样本喂入(仅初始化期); 初始化完成后本函数首条件恒假, 零持续成本。
// 语义(用户方案): 连续5s静止确认 → 当时尾随2s窗(=静止7s段的第5~7秒)快照为初始化数据;
//   静止断裂冻结快照; 新静止段再次满足则重新快照。封盘在首帧雷达的初始化分支(Process)。
void ImuProcess::detector_update(const sensor_msgs::Imu::ConstPtr &msg)
{
  if (!imu_need_init || init_mode != 1) return;
  if ((int)det_w.size() != MAX_INI_COUNT)
  {
    det_w.assign(MAX_INI_COUNT, V3D::Zero());
    det_a.assign(MAX_INI_COUNT, V3D::Zero());
  }
  det_t_last = msg->header.stamp.toSec();
  const V3D w(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const V3D a(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  if (det_cnt >= MAX_INI_COUNT)   // 环满弹出最老(det_head处)
  {
    const V3D &ow = det_w[det_head], &oa = det_a[det_head];
    det_w_sum -= ow;
    det_a_sum -= oa;
    det_w2_sum -= ow.cwiseProduct(ow);
    det_adev_sum -= fabs(oa.norm() - G_m_s2);
    det_cnt--;
  }
  det_w[det_head] = w;
  det_a[det_head] = a;
  det_w_sum += w;
  det_a_sum += a;
  det_w2_sum += w.cwiseProduct(w);
  det_adev_sum += fabs(a.norm() - G_m_s2);
  det_head = (det_head + 1) % MAX_INI_COUNT;
  det_cnt++;
  if (++det_step >= 20) { det_step = 0; det_evaluate(); }   // 0.1s步进(与Python规格一致)
}

void ImuProcess::det_evaluate()
{
  if (det_cnt < MAX_INI_COUNT) return;
  const int n = MAX_INI_COUNT;
  const double DEG2RAD = 0.017453292519943295;
  const V3D mean_w = det_w_sum / n;
  // ① max轴 std(ω)  ② mean|‖a‖-g|  ③ 前后半窗加计方向夹角  ④ ‖mean(ω)‖
  const V3D var_w = det_w2_sum / n - mean_w.cwiseProduct(mean_w);
  const double std_w = sqrt(var_w.maxCoeff());
  const double acc_dev = det_adev_sum / n;
  V3D h1 = V3D::Zero(), h2 = V3D::Zero();
  for (int k = 0; k < n; ++k)
  {
    const int idx = (det_head + k) % n;   // 从最老到最新
    if (k < n / 2) h1 += det_a[idx]; else h2 += det_a[idx];
  }
  const double cos_t = h1.dot(h2) / (h1.norm() * h2.norm());
  const double tilt = acos(std::min(1.0, std::max(-1.0, cos_t)));
  static bool diag_once = false;
  if (!diag_once) { diag_once = true;
    ROS_INFO("[diag#7] 首窗判据: std=%.4f accdev=%.4f tilt=%.3f° meangyr=%.4f (阈值 %.2f/%.2f/%.1f°/%.2f)",
             std_w, acc_dev / G_m_s2, tilt / DEG2RAD, mean_w.norm(), init_th_gyr_std, init_th_acc_dev, init_th_tilt_deg, init_th_mean_gyr); }
  const bool ok = std_w < init_th_gyr_std &&
                  acc_dev < init_th_acc_dev * G_m_s2 &&
                  tilt < init_th_tilt_deg * DEG2RAD &&
                  mean_w.norm() < init_th_mean_gyr;
  if (ok)
  {
    det_streak += 20;
    if (det_streak >= init_confirm_frame && !det_in_stretch)
    {
      // 资格时刻: 尾随2s窗即静止7s段的第5~7秒 → 快照(仅此转换瞬间写, 避免跨线程竞争)
      det_snap_acc = det_a_sum / n;
      det_snap_gyr = det_w_sum / n;
      if (!det_latched) det_latch_t = det_t_last;   // 只记首次LATCH时刻(先于立旗写入)
      det_latched = true;
      det_in_stretch = true;
      det_frozen = false;
      ROS_INFO("[init] 静止段LATCH@t=%.3f: |a|=%.4f mean_gyr=(%.2f,%.2f,%.2f)mrad/s "
               "std=%.4f accdev=%.4fg tilt=%.3f°",
               det_t_last, det_snap_acc.norm(), det_snap_gyr[0] * 1e3, det_snap_gyr[1] * 1e3,
               det_snap_gyr[2] * 1e3, std_w, acc_dev / G_m_s2, tilt / DEG2RAD);
    }
  }
  else
  {
    det_streak = 0;
    if (det_in_stretch)
    {
      det_frozen = true;        // 仅日志语义: 快照保留, 新静止段再满足时会被覆盖
      det_in_stretch = false;
      ROS_INFO("[init] 静止段冻结@t=%.3f(等待首帧雷达封盘)", det_t_last);
    }
  }
}

// [移植改动#5] 陀螺bias初值注入(2026-09-16): 官方写死0靠在线收敛, 但公司设备
// 实测静止bias=(-11.1,2.8,-0.7)mrad/s(疑电机反扭矩), 拐弯段大角速度放大其误差
void ImuProcess::set_gyro_bias_init(const V3D &b_g) { gyro_bias_init = b_g; }

void ImuProcess::IMU_init(const MeasureGroup &meas, StatesGroup &state_inout, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  ROS_INFO("IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  V3D cur_acc, cur_gyr;

  if (b_first_frame)
  {
    Reset();
    N = 1;
    b_first_frame = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    // first_lidar_time = meas.lidar_frame_beg_time;
    // cout<<"init acc norm: "<<mean_acc.norm()<<endl;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    // cov_acc = cov_acc * (N - 1.0) / N + (cur_acc -
    // mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N); cov_gyr
    // = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr -
    // mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N++;
  }
  IMU_mean_acc_norm = mean_acc.norm();
  state_inout.gravity = -mean_acc / mean_acc.norm() * G_m_s2;
  state_inout.rot_end = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));
  state_inout.bias_g = gyro_bias_init; // [改动#5] 原Zero3d; 实测初值由yaml注入

  last_imu = meas.imu.back();
}

void ImuProcess::Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  pcl_out = *(meas.lidar);
  /*** sort point clouds by offset time ***/
  const double &pcl_beg_time = meas.lidar_frame_beg_time;
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  const double &pcl_end_time = pcl_beg_time + pcl_out.points.back().curvature / double(1000);
  meas.last_lio_update_time = pcl_end_time;
  const double &pcl_end_offset_time = pcl_out.points.back().curvature / double(1000);

  livo::Prediction step;
  step.useImu = false;
  step.dt = b_first_frame ? 0.1 : pcl_beg_time - time_last_scan;
  b_first_frame = false;
  time_last_scan = pcl_beg_time;
  step.gyroVariance = cov_gyr;
  step.accelVariance = cov_acc;
  filter_.predict(state_inout, step);

  if (lidar_type != L515)
  {
    auto it_pcl = pcl_out.points.end() - 1;
    double dt_j = 0.0;
    for(; it_pcl != pcl_out.points.begin(); it_pcl--)
    {
        dt_j= pcl_end_offset_time - it_pcl->curvature/double(1000);
        M3D R_jk(Exp(state_inout.bias_g, - dt_j));
        V3D P_j(it_pcl->x, it_pcl->y, it_pcl->z);
        // Using rotation and translation to un-distort points
        V3D p_jk;
        p_jk = - state_inout.rot_end.transpose() * state_inout.vel_end * dt_j;
  
        V3D P_compensate =  R_jk * P_j + p_jk;
  
        /// save Undistorted points and their rotation
        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);
    }
  }
}


void ImuProcess::UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  pcl_out.clear();
  MeasureGroup &meas = lidar_meas.measures.back();
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu);
  const double prop_beg_time = last_prop_end_time;
  const double prop_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;

  if (lidar_meas.lio_vio_flg == LIO)
  {
    pcl_wait_proc.resize(lidar_meas.pcl_proc_cur->points.size());
    pcl_wait_proc = *(lidar_meas.pcl_proc_cur);
    lidar_meas.lidar_scan_index_now = 0;
    IMUpose.push_back(set_pose6d(0.0, acc_s_last, angvel_last, state_inout.vel_end, state_inout.pos_end, state_inout.rot_end));
  }

  if (!imu_time_init)
  {
    state_inout.inv_expo_time = 1.0;
    imu_time_init = true;
  }

  // Each step uses corrected body measurements. Keep the measurement timing
  // and per-point pose history here, with all state propagation in the filter.
  livo::Prediction step;
  step.gyroVariance = cov_gyr;
  step.accelVariance = cov_acc;
  step.gyroBiasVariance = cov_bias_gyr;
  step.accelBiasVariance = cov_bias_acc;
  step.inverseExposureVariance = cov_inv_expo;
  step.estimateBias = ba_bg_est_en;
  step.estimateGravity = gravity_est_en;
  step.estimateExposure = exposure_estimate_en;

  if (lidar_meas.lio_vio_flg == LIO || lidar_meas.lio_vio_flg == VIO)
  {
    for (size_t i = 0; i + 1 < v_imu.size(); ++i)
    {
      const auto &head = v_imu[i];
      const auto &tail = v_imu[i + 1];
      const double head_time = head->header.stamp.toSec();
      const double tail_time = tail->header.stamp.toSec();
      if (tail_time < prop_beg_time) continue;

      V3D angvel_avr, acc_avr;
      angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
          0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
          0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
      acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
          0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
          0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);
      fout_imu << setw(10) << head_time - first_lidar_time << " " << angvel_avr.transpose() << " " << acc_avr.transpose() << endl;

      step.angularVelocity = angvel_avr - state_inout.bias_g;
      step.specificForce = acc_avr * G_m_s2 / mean_acc.norm() - state_inout.bias_a;

      // Preserve the original priority when one sample pair spans both boundaries.
      double offs_t;
      if (head_time < prop_beg_time)
      {
        step.dt = tail_time - prop_beg_time;
        offs_t = tail_time - prop_beg_time;
      }
      else if (i + 2 != v_imu.size())
      {
        step.dt = tail_time - head_time;
        offs_t = tail_time - prop_beg_time;
      }
      else
      {
        step.dt = prop_end_time - head_time;
        offs_t = prop_end_time - prop_beg_time;
      }

      filter_.predict(state_inout, step);
      angvel_last = step.angularVelocity;
      acc_s_last = step.worldAcceleration(state_inout);
      IMUpose.push_back(set_pose6d(offs_t, acc_s_last, angvel_last, state_inout.vel_end,
                                   state_inout.pos_end, state_inout.rot_end));
    }
    lidar_meas.last_lio_update_time = prop_end_time;
  }

  last_imu = v_imu.back();
  last_prop_end_time = prop_end_time;
  if (pcl_wait_proc.points.size() < 1) return;

  /*** undistort each lidar point (backward propagation), ONLY working for LIO
   * update ***/
  if (lidar_meas.lio_vio_flg == LIO)
  {
    auto it_pcl = pcl_wait_proc.points.end() - 1;
    M3D extR_Ri(Lid_rot_to_IMU.transpose() * state_inout.rot_end.transpose());
    V3D exrR_extT(Lid_rot_to_IMU.transpose() * Lid_offset_to_IMU);
    for (auto it_kp = IMUpose.end() - 1; it_kp != IMUpose.begin(); it_kp--)
    {
      auto head = it_kp - 1;
      M3D R_imu;
      V3D acc_imu, vel_imu, pos_imu, angvel_avr;
      R_imu << MAT_FROM_ARRAY(head->rot);
      acc_imu << VEC_FROM_ARRAY(head->acc);
      // cout<<"head imu acc: "<<acc_imu.transpose()<<endl;
      vel_imu << VEC_FROM_ARRAY(head->vel);
      pos_imu << VEC_FROM_ARRAY(head->pos);
      angvel_avr << VEC_FROM_ARRAY(head->gyr);

      // printf("head->offset_time: %lf \n", head->offset_time);
      // printf("it_pcl->curvature: %lf pt dt: %lf \n", it_pcl->curvature,
      // it_pcl->curvature / double(1000) - head->offset_time);

      for (; it_pcl->curvature / double(1000) > head->offset_time; it_pcl--)
      {
        const double dt = it_pcl->curvature / double(1000) - head->offset_time;

        /* Transform to the 'end' frame */
        M3D R_i(R_imu * Exp(angvel_avr, dt));
        V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - state_inout.pos_end);

        V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
        // V3D P_compensate = Lid_rot_to_IMU.transpose() *
        // (state_inout.rot_end.transpose() * (R_i * (Lid_rot_to_IMU * P_i +
        // Lid_offset_to_IMU) + T_ei) - Lid_offset_to_IMU);
        V3D P_compensate = (extR_Ri * (R_i * (Lid_rot_to_IMU * P_i + Lid_offset_to_IMU) + T_ei) - exrR_extT);

        /// save Undistorted points and their rotation
        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);

        if (it_pcl == pcl_wait_proc.points.begin()) break;
      }
    }
    pcl_out = pcl_wait_proc;
    pcl_wait_proc.clear();
    IMUpose.clear();
  }
}

void ImuProcess::Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_)
{
  double t1, t2, t3;
  t1 = omp_get_wtime();
  ROS_ASSERT(lidar_meas.lidar != nullptr);
  if (!imu_en)
  {
    Forward_without_imu(lidar_meas, stat, *cur_pcl_un_);
    return;
  }

  MeasureGroup meas = lidar_meas.measures.back();

  if (imu_need_init)
  {
    double pcl_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
    // lidar_meas.last_lio_update_time = pcl_end_time;

    if (meas.imu.empty()) { return; };
    bool init_done = false;

    // 封盘按数据时刻判: 帧结束时刻须不早于LATCH时刻(=在线到达序的语义)。
    // 只看det_latched旗标时, 结果取决于解算线程相对喂入线程的快慢 → 起始帧会在不同帧之间漂移
    if (init_mode == 1 && det_latched && pcl_end_time >= det_latch_t)
    {
      /// [改动#7] 自动静止选段: 检测器已在雷达前锁定静止窗, 首帧雷达处封盘写入状态
      IMU_mean_acc_norm = det_snap_acc.norm();
      mean_acc = det_snap_acc;   // ★UndistortPcl用mean_acc.norm()归一化加计,
      mean_gyr = det_snap_gyr;   //  绕过IMU_init时漏设会×9.81放大→位置爆炸(09-19实测)
      stat.gravity = -det_snap_acc / IMU_mean_acc_norm * G_m_s2;
      stat.rot_end = Eye3d;
      stat.bias_g = gyro_bias_init;
      init_iter_num = MAX_INI_COUNT + 1;
      init_done = true;
      ROS_INFO("[改动#7] IMU init(自动静止窗): |a|=%.4f gravity=(%.3f,%.3f,%.3f) "
               "窗mean_gyr=(%.2f,%.2f,%.2f)mrad/s",
               IMU_mean_acc_norm, stat.gravity[0], stat.gravity[1], stat.gravity[2],
               det_snap_gyr[0] * 1e3, det_snap_gyr[1] * 1e3, det_snap_gyr[2] * 1e3);
    }
    else
    {
      /// The very first lidar frame
      IMU_init(meas, stat, init_iter_num);
      if (init_mode == 0)
      {
        init_done = init_iter_num > MAX_INI_COUNT;   // 原语义(init_mode=0行为逐字节不变)
      }
      else
      {
        /// [改动#7] 未锁定: 继续等静止段(雷达帧照常丢弃); 超时回退(legacy累计仍在IMU_init里进行)
        if (det_wait_t0 < 0) det_wait_t0 = meas.imu.back()->header.stamp.toSec();
        if (meas.imu.back()->header.stamp.toSec() - det_wait_t0 > init_timeout_sec)
        {
          init_done = true;
          ROS_WARN("[改动#7] 静止检测超时(%.0fs)未锁定, 回退旧逻辑初始化", init_timeout_sec);
        }
      }
    }

    imu_need_init = true;

    last_imu = meas.imu.back();

    if (init_done)
    {
      // cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2);
      imu_need_init = false;
      ROS_INFO("IMU Initials: Gravity: %.4f %.4f %.4f %.4f; acc covarience: "
               "%.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f \n",
               stat.gravity[0], stat.gravity[1], stat.gravity[2], mean_acc.norm(), cov_acc[0], cov_acc[1], cov_acc[2], cov_gyr[0], cov_gyr[1],
               cov_gyr[2]);
      ROS_INFO("IMU Initials: ba covarience: %.8f %.8f %.8f; bg covarience: "
               "%.8f %.8f %.8f",
               cov_bias_acc[0], cov_bias_acc[1], cov_bias_acc[2], cov_bias_gyr[0], cov_bias_gyr[1], cov_bias_gyr[2]);
      fout_imu.open(DEBUG_FILE_DIR("imu.txt"), ios::out);
    }

    return;
  }

  UndistortPcl(lidar_meas, stat, *cur_pcl_un_);
  // cout << "[ IMU ] undistorted point num: " << cur_pcl_un_->size() << endl;
}