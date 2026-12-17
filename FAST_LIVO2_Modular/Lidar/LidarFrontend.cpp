/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "LidarFrontend.h"
#include <utility>

namespace livo {
namespace {
// Match the original PCL transformation, which stores XYZ in float.
V3D worldPoint(const StatesGroup& state, const VoxelMapManager& map, const V3D& point)
{
    const V3D p = state.rot_end * (map.extR_ * point + map.extT_) + state.pos_end;
    return p.cast<float>().cast<double>();
}
} // namespace

LidarFrontend::LidarFrontend(VoxelMapManager& map, const PointCloudXYZI::Ptr& body,
                             std::size_t rawCount, const StatesGroup& prior)
    : map_(map), rawCount_(rawCount), prior_(prior), points_(body->size())
{
    const auto& config = map_.config_setting_;
    for (std::size_t i = 0; i < points_.size(); ++i) {
        auto& pv = points_[i];
        const auto& p = body->points[i];
        pv.point_b << p.x, p.y, p.z;
        V3D adjusted = pv.point_b;
        if (adjusted.z() == 0) adjusted.z() = 0.001;
        calcBodyCov(adjusted, config.dept_err_, config.beam_err_, pv.body_var);
        adjusted = map_.extR_ * adjusted + map_.extT_;
        pv.point_crossmat << SKEW_SYM_MATRX(adjusted);
    }
}

bool LidarFrontend::linearize(const StatesGroup& candidate, LidarObservation& obs)
{
    const M3D rotationCov = candidate.cov.block<3, 3>(0, 0);
    const M3D translationCov = candidate.cov.block<3, 3>(3, 3);
    for (auto& pv : points_) {
        pv.point_w = worldPoint(candidate, map_, pv.point_b);
        const M3D& cross = pv.point_crossmat;
        pv.var = candidate.rot_end * pv.body_var * candidate.rot_end.transpose()
                 + (-cross) * rotationCov * (-cross.transpose()) + translationCov;
    }
    map_.BuildResidualListOMP(points_, matches_);
    const auto count = static_cast<Eigen::Index>(matches_.size());
    obs.H.resize(count, 6);
    obs.residual.resize(count);
    obs.inverseVariance.resize(count);
    double total = 0.0;
    for (Eigen::Index i = 0; i < count; ++i) {
        const auto& match = matches_[i];
        const V3D point = map_.extR_ * match.point_b_ + map_.extT_;
        M3D cross;
        cross << SKEW_SYM_MATRX(point);

        // The original noise model uses the fixed propagated pose. The
        // Jacobian and correspondences use the current iterate instead.
        const V3D world = prior_.rot_end * point + prior_.pos_end;
        Eigen::Matrix<double, 1, 6> planeJ;
        planeJ.block<1, 3>(0, 0) = world - match.center_;
        planeJ.block<1, 3>(0, 3) = -match.normal_;
        const M3D var = prior_.rot_end * map_.extR_ * match.body_cov_
                        * (prior_.rot_end * map_.extR_).transpose();
        const double planeVariance = planeJ * match.plane_var_ * planeJ.transpose();
        obs.inverseVariance(i) = 1.0 / (0.001 + planeVariance + match.normal_.transpose() * var * match.normal_);
        const V3D direction = cross * candidate.rot_end.transpose() * match.normal_;
        obs.H.row(i) << direction.transpose(), match.normal_.transpose();
        obs.residual(i) = match.dis_to_plane_;
        total += std::abs(match.dis_to_plane_);
    }
    std::cout << "[ LIO ] Raw feature num: " << rawCount_ << ", downsampled feature num:" << points_.size()
              << " effective feature num: " << count << " average residual: "
              << (count ? total / count : 0.0) << std::endl;
    return count != 0;
}

std::vector<pointWithVar> LidarFrontend::insertIntoMap(const StatesGroup& posterior)
{
    const M3D rotation = posterior.rot_end * map_.extR_;
    for (auto& pv : points_) {
        pv.point_w = worldPoint(posterior, map_, pv.point_b);
        const M3D& cross = pv.point_crossmat;
        pv.var = rotation * pv.body_var * rotation.transpose()
                 + (-cross) * posterior.cov.block<3, 3>(0, 0) * (-cross).transpose()
                 + posterior.cov.block<3, 3>(3, 3);
    }
    map_.UpdateVoxelMap(points_);
    return std::move(points_);
}
} // namespace livo
