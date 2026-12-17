#pragma once
#include "IFilter.h"
#include "voxel_map.h"

namespace livo {

// One frame of point-to-plane observations. Prepared once before the filter
// loop, rematched at every candidate, inserted only after the final update.
class LidarFrontend {
public:
    LidarFrontend(VoxelMapManager& map, const PointCloudXYZI::Ptr& body,
                  std::size_t rawCount, const StatesGroup& prior);
    bool linearize(const StatesGroup& candidate, LidarObservation& obs);
    std::vector<pointWithVar> insertIntoMap(const StatesGroup& posterior);
    const std::vector<PointToPlane>& matches() const { return matches_; }

private:
    VoxelMapManager& map_;
    std::size_t rawCount_;
    const StatesGroup& prior_;
    std::vector<pointWithVar> points_;
    std::vector<PointToPlane> matches_;
};
} // namespace livo
