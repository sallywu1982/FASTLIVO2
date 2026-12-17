/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "OriginalESIKF.h"
#include <stdexcept>

namespace livo {

void OriginalESIKF::updateLidar(StatesGroup& state, const StatesGroup& prior,
                                int maxIterations, const LidarModel& model)
{
    using Covariance = Eigen::Matrix<double, DIM_STATE, DIM_STATE>;
    StatesGroup candidate = state;
    LidarObservation obs;
    int rematches = 0;
    for (int i = 0; i < maxIterations; ++i) {
        if (!model(candidate, obs) || obs.H.rows() == 0) return;
        if (obs.H.cols() != 6 || obs.H.rows() != obs.residual.size() ||
            obs.H.rows() != obs.inverseVariance.size())
            throw std::invalid_argument("LiDAR expects N x 6 Jacobians, N residuals and N weights");

        // Keep the original multiplication order and six-column normal equations.
        Eigen::MatrixXd weightedTranspose(6, obs.H.rows());
        for (Eigen::Index j = 0; j < obs.H.rows(); ++j)
            weightedTranspose.col(j) = obs.H.row(j).transpose() * obs.inverseVariance(j);
        const Eigen::VectorXd innovation = -obs.residual;
        Covariance normal = Covariance::Zero();
        normal.block<6, 6>(0, 0) = weightedTranspose * obs.H;
        const Covariance posterior = (normal.block<DIM_STATE, DIM_STATE>(0, 0) +
            candidate.cov.block<DIM_STATE, DIM_STATE>(0, 0).inverse()).inverse();
        Covariance gainH = Covariance::Zero();
        gainH.block<DIM_STATE, 6>(0, 0) =
            posterior.block<DIM_STATE, 6>(0, 0) * normal.block<6, 6>(0, 0);
        const auto deltaPrior = prior - candidate;
        const Eigen::Matrix<double, DIM_STATE, 1> dx =
            posterior.block<DIM_STATE, 6>(0, 0) * (weightedTranspose * innovation)
            + deltaPrior.block<DIM_STATE, 1>(0, 0)
            - gainH.block<DIM_STATE, 6>(0, 0) * deltaPrior.block<6, 1>(0, 0);
        candidate += dx;

        const bool converged = dx.head<3>().norm() * 57.3 < 0.01 &&
                               dx.segment<3>(3).norm() * 100 < 0.015;
        if (converged || (rematches == 0 && i == maxIterations - 2)) ++rematches;
        if (rematches >= 2 || i == maxIterations - 1) {
            // Repeated relinearizations use the SAME covariance, committed once.
            const Covariance identity = Covariance::Identity();
            candidate.cov = (identity - gainH) * candidate.cov;
            state = candidate;
            return;
        }
    }
}

} // namespace livo
