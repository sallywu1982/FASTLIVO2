/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#pragma once

#include "State.h"

namespace livo {

// One synchronized interval. INS has applied scale and bias corrections.
// The filter applies dt^2 to the variance parameters during discretization.
struct Prediction
{
    double dt = 0.0;  // seconds
    bool useImu = true;
    V3D angularVelocity = V3D::Zero();  // rad/s, IMU frame
    V3D specificForce = V3D::Zero();    // m/s^2, IMU frame

    V3D gyroVariance = V3D::Zero();
    V3D accelVariance = V3D::Zero();
    V3D gyroBiasVariance = V3D::Zero();
    V3D accelBiasVariance = V3D::Zero();
    double inverseExposureVariance = 0.0;
    bool estimateBias = true;
    bool estimateGravity = true;
    bool estimateExposure = true;

    // Deskewing and velocity integration use the same end-of-interval attitude.
    V3D worldAcceleration(const StatesGroup& end) const
    {
        return end.rot_end * specificForce + end.gravity;
    }
};
} // namespace livo
