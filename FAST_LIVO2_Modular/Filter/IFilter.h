#pragma once

#include "Prediction.h"
#include <functional>

namespace livo {

// Both front ends emit r = h(x) - z. The solver applies the minus sign.
// H covers the leading pose columns (+ inverse exposure for forward vision).
struct LidarObservation {
    Eigen::MatrixXd H;                // N x 6
    Eigen::VectorXd residual;         // signed distances in metres
    Eigen::VectorXd inverseVariance;  // diagonal of R^-1
};

struct VisualObservation {
    Eigen::MatrixXd H;                // N x 6 or N x 7
    Eigen::VectorXd residual;         // photometric residuals
    float meanSquaredError = 0.0f;    // over valid pixels only
};

// Synchronous callbacks. They relinearize at the supplied candidate, and
// return false when no measurements are available. Never retain a callback.
using LidarModel = std::function<bool(const StatesGroup&, LidarObservation&)>;
using VisualModel = std::function<bool(const StatesGroup&, int level, int iteration,
                                       VisualObservation&)>;

class IFilter {
public:
    virtual ~IFilter() = default;

    // Fusion owns the state. These methods are the only iterative estimator
    // entry points; a model must never add a prior or update state.cov.
    virtual void predict(StatesGroup& state, const Prediction& step) = 0;
    virtual void updateLidar(StatesGroup& state, const StatesGroup& prior,
                             int maxIterations, const LidarModel& model) = 0;
    virtual void updateVisual(StatesGroup& state, const StatesGroup& prior,
                              int levels, int maxIterations, double pixelVariance,
                              const VisualModel& model) = 0;
};

} // namespace livo
