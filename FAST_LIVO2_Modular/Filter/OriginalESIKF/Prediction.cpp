/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "OriginalESIKF.h"

namespace livo {

void OriginalESIKF::predict(StatesGroup& state, const Prediction& step)
{
    const double dt = step.dt;
    const M3D eye = M3D::Identity();
    MD(DIM_STATE, DIM_STATE) F_x = MD(DIM_STATE, DIM_STATE)::Identity();
    MD(DIM_STATE, DIM_STATE) cov_w = MD(DIM_STATE, DIM_STATE)::Zero();
    F_x.block<3, 3>(3, 7) = eye * dt;

    if (!step.useImu)
    {
        // In lidar-only mode the gyro bias slot represents constant angular velocity.
        const M3D Exp_f = Exp(state.bias_g, dt);
        F_x.block<3, 3>(0, 0) = Exp(state.bias_g, -dt);
        F_x.block<3, 3>(0, 10) = eye * dt;
        cov_w.block<3, 3>(10, 10).diagonal() = step.gyroVariance * dt * dt;
        cov_w.block<3, 3>(7, 7).diagonal() = step.accelVariance * dt * dt;
        state.cov = F_x * state.cov * F_x.transpose() + cov_w;
        state.rot_end = state.rot_end * Exp_f;
        state.pos_end = state.pos_end + state.vel_end * dt;
        return;
    }

    // The error transition and noise use the rotation at the start of the step.
    const M3D Exp_f = Exp(step.angularVelocity, dt);
    M3D acc_skew;
    acc_skew << SKEW_SYM_MATRX(step.specificForce);
    F_x.block<3, 3>(0, 0) = Exp(step.angularVelocity, -dt);
    F_x.block<3, 3>(7, 0) = -state.rot_end * acc_skew * dt;
    if (step.estimateBias)
    {
        F_x.block<3, 3>(0, 10) = -eye * dt;
        F_x.block<3, 3>(7, 13) = -state.rot_end * dt;
    }
    if (step.estimateGravity) F_x.block<3, 3>(7, 16) = eye * dt;

    if (step.estimateExposure) cov_w(6, 6) = step.inverseExposureVariance * dt * dt;
    cov_w.block<3, 3>(0, 0).diagonal() = step.gyroVariance * dt * dt;
    cov_w.block<3, 3>(7, 7) = state.rot_end * step.accelVariance.asDiagonal() * state.rot_end.transpose() * dt * dt;
    cov_w.block<3, 3>(10, 10).diagonal() = step.gyroBiasVariance * dt * dt;
    cov_w.block<3, 3>(13, 13).diagonal() = step.accelBiasVariance * dt * dt;
    state.cov = F_x * state.cov * F_x.transpose() + cov_w;

    state.rot_end = state.rot_end * Exp_f;
    const V3D acc_imu = step.worldAcceleration(state);
    state.pos_end = state.pos_end + state.vel_end * dt + 0.5 * acc_imu * dt * dt;
    state.vel_end = state.vel_end + acc_imu * dt;
}
} // namespace livo
