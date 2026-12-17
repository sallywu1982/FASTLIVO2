#pragma once
#include "IFilter.h"

namespace livo {

class OriginalESIKF final : public IFilter {
public:
    void predict(StatesGroup& state, const Prediction& step) override;
    void updateLidar(StatesGroup& state, const StatesGroup& prior,
                     int maxIterations, const LidarModel& model) override;
    void updateVisual(StatesGroup& state, const StatesGroup& prior,
                      int levels, int maxIterations, double pixelVariance,
                      const VisualModel& model) override;
};

} // namespace livo
