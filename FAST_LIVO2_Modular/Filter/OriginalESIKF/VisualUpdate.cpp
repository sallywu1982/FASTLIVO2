/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "OriginalESIKF.h"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace livo {
namespace {
using Covariance = Eigen::Matrix<double, DIM_STATE, DIM_STATE>;
using Increment = Eigen::Matrix<double, DIM_STATE, 1>;

template<int Columns>
Increment visualStep(const StatesGroup& candidate, const StatesGroup& prior,
                     const VisualObservation& obs, double variance, Covariance& gainH)
{
    Covariance normal = Covariance::Zero();
    normal.block<Columns, Columns>(0, 0) = obs.H.transpose() * obs.H;
    const Covariance posterior = (normal + (candidate.cov / variance).inverse()).inverse();
    const auto deltaPrior = prior - candidate;
    gainH.setZero();
    gainH.block<DIM_STATE, Columns>(0, 0) =
        posterior.block<DIM_STATE, Columns>(0, 0) * normal.block<Columns, Columns>(0, 0);
    return -posterior.block<DIM_STATE, Columns>(0, 0) * (obs.H.transpose() * obs.residual)
           + deltaPrior - gainH.block<DIM_STATE, Columns>(0, 0) * deltaPrior.head<Columns>();
}
} // namespace

void OriginalESIKF::updateVisual(StatesGroup& state, const StatesGroup& prior,
                                 int levels, int maxIterations, double pixelVariance,
                                 const VisualModel& model)
{
    if (!(pixelVariance > 0) || !std::isfinite(pixelVariance))
        throw std::invalid_argument("Visual pixel variance must be positive and finite");

    StatesGroup candidate = state;
    Covariance gainH = Covariance::Zero();
    bool updated = false;
    VisualObservation obs;
    for (int level = levels - 1; level >= 0; --level) {
        float lastError = std::numeric_limits<float>::max();
        StatesGroup previous = candidate;
        for (int i = 0; i < maxIterations; ++i) {
            if (!model(candidate, level, i, obs) || obs.H.rows() == 0) {
                candidate = previous;
                break;
            }
            if ((obs.H.cols() != 6 && obs.H.cols() != 7) || obs.H.rows() != obs.residual.size())
                throw std::invalid_argument("Vision expects N x 6 or N x 7 Jacobians and N residuals");
            if (!(obs.meanSquaredError <= lastError)) {
                candidate = previous;
                break;
            }
            previous = candidate;
            lastError = obs.meanSquaredError;
            const Increment dx = obs.H.cols() == 6
                ? visualStep<6>(candidate, prior, obs, pixelVariance, gainH)
                : visualStep<7>(candidate, prior, obs, pixelVariance, gainH);
            candidate += dx;
            updated = true;
            if (dx.head<3>().norm() * 57.3f < 0.001f &&
                dx.segment<3>(3).norm() * 100.0f < 0.001f) break;
        }
    }
    if (updated) {
        // All levels share the LiDAR posterior as their prior. Only the last
        // accepted linearization contributes to the covariance update.
        candidate.cov -= gainH * candidate.cov;
        state = candidate;
    }
}

} // namespace livo
