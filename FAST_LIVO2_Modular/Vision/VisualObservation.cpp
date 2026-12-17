/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "vio.h"
#include <cstddef>

namespace
{
// All pixels in one patch share the bilinear weights. Keep the sampling and
// gradient arithmetic in float for compatibility with the original frontend.
struct PatchSampler
{
  const uint8_t *first;
  std::ptrdiff_t dy;
  int dx;
  float tl, tr, bl, br;

  bool project(const cv::Mat &image, const V2D &pixel, int scale, int size, int half)
  {
    if (!pixel.allFinite() || pixel[0] < 0 || pixel[1] < 0 ||
        pixel[0] >= image.cols || pixel[1] >= image.rows) return false;

    const int u = floorf(pixel[0] / scale) * scale;
    const int v = floorf(pixel[1] / scale) * scale;
    // Preserve the original conservative border for centered gradients.
    const int margin = (size + half + 1) * scale;
    if (u < (half + 1) * scale || v < (half + 1) * scale ||
        u + margin >= image.cols || v + margin >= image.rows) return false;

    const float du = (static_cast<float>(pixel[0]) - u) / scale;
    const float dv = (static_cast<float>(pixel[1]) - v) / scale;
    tl = (1.0 - du) * (1.0 - dv);
    tr = du * (1.0 - dv);
    bl = (1.0 - du) * dv;
    br = du * dv;
    dx = scale;
    dy = static_cast<std::ptrdiff_t>(image.step[0]) * scale;
    first = image.ptr<uint8_t>(v - half * scale) + (u - half * scale);
    return true;
  }

  float sample(const uint8_t *p) const
  {
    return tl * p[0] + tr * p[dx] + bl * p[dy] + br * p[dy + dx];
  }

  MD(1, 2) gradient(const uint8_t *p) const
  {
    MD(1, 2) grad;
    grad << 0.5f * (sample(p + dx) - sample(p - dx)),
            0.5f * (sample(p + dy) - sample(p - dy));
    return grad;
  }
};

// Keep a fixed row for each pixel, including rejected projections. A pixel
// valid at a previous candidate can move outside the image on the next one.
void clearRows(livo::VisualObservation &obs, int rows, int columns)
{
  obs.H.setZero(rows, columns);
  obs.residual.setZero(rows);
  obs.meanSquaredError = 0.0f;
}
} // namespace

void VIOManager::precomputeReferencePatches(int level)
{
  H_sub_inv.setZero(total_points * patch_size_total, 6);
  valid_reference_.assign(total_points, false);
  const int scale = (1 << level);
  for (int i = 0; i < total_points; ++i)
  {
    const VisualPoint *pt = visual_submap->voxel_points[i];
    const Feature *ref = visual_submap->references[i];
    if (!pt || !ref) continue;
    PatchSampler patch;
    if (!patch.project(ref->img_, ref->px_, scale, patch_size, patch_size_half)) continue;

    const double depth = (pt->pos_ - ref->pos()).norm();
    const V3D pf = ref->f_ * depth;
    const M3D R_ref_w = ref->T_f_w_.rotation_matrix();
    MD(2, 3) Jdpi;
    computeProjectionJacobian(pf, Jdpi);
    M3D p_w_hat;
    p_w_hat << SKEW_SYM_MATRX(pt->pos_);

    valid_reference_[i] = true;
    for (int x = 0; x < patch_size; ++x)
    {
      const uint8_t *pixel = patch.first + x * patch.dy;
      for (int y = 0; y < patch_size; ++y, pixel += scale)
      {
        MD(1, 2) Jimg = patch.gradient(pixel);
        Jimg = Jimg * (1.0 / scale);
        const MD(1, 3) JdR = Jimg * Jdpi * R_ref_w * p_w_hat;
        const MD(1, 3) Jdt = -Jimg * Jdpi * R_ref_w;
        H_sub_inv.block<1, 6>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt;
      }
    }
  }
}

bool VIOManager::buildInverseObservation(const cv::Mat &img, const StatesGroup &candidate, int level,
                                         livo::VisualObservation &obs)
{
  clearRows(obs, total_points * patch_size_total, 6);
  const M3D &Rwi = candidate.rot_end;
  const V3D &Pwi = candidate.pos_end;
  M3D P_wi_hat;
  P_wi_hat << SKEW_SYM_MATRX(Pwi);
  const M3D rot = Rci * Rwi.transpose();
  const V3D pos = -Rci * Rwi.transpose() * Pwi + Pci;
  const int scale = (1 << level);

  int n_meas = 0;
  float error = 0.0f;
  for (int i = 0; i < total_points; ++i)
  {
    if (!valid_reference_[i]) continue;
    const V3D pf = rot * visual_submap->voxel_points[i]->pos_ + pos;
    PatchSampler patch;
    if (!patch.project(img, cam->world2cam(pf), scale, patch_size, patch_size_half)) continue;

    const auto &reference = visual_submap->warp_patch[i];
    float patch_error = 0.0f;
    for (int x = 0; x < patch_size; ++x)
    {
      const uint8_t *pixel = patch.first + x * patch.dy;
      for (int y = 0; y < patch_size; ++y, pixel += scale)
      {
        const int offset = x * patch_size + y;
        const int row = i * patch_size_total + offset;
        const double res = patch.sample(pixel) - reference[patch_size_total * level + offset];
        obs.residual(row) = res;
        patch_error += res * res;

        const MD(1, 3) J_dR = H_sub_inv.block<1, 3>(row, 0);
        const MD(1, 3) J_dt = H_sub_inv.block<1, 3>(row, 3);
        const MD(1, 3) JdR = J_dR * Rwi + J_dt * P_wi_hat * Rwi;
        const MD(1, 3) Jdt = J_dt * Rwi;
        obs.H.block<1, 6>(row, 0) << JdR, Jdt;
        ++n_meas;
      }
    }
    visual_submap->errors[i] = patch_error;
    error += patch_error;
  }
  if (n_meas == 0) return false;
  obs.meanSquaredError = error / n_meas;
  return true;
}

bool VIOManager::buildForwardObservation(const cv::Mat &img, const StatesGroup &candidate, int level,
                                         livo::VisualObservation &obs)
{
  // Forward mode keeps the exposure column zero when exposure is fixed.
  clearRows(obs, total_points * patch_size_total, 7);
  const M3D rot = Rci * candidate.rot_end.transpose();
  const V3D pos = -Rci * candidate.rot_end.transpose() * candidate.pos_end + Pci;
  int n_meas = 0;
  float error = 0.0f;

#ifdef MP_EN
  omp_set_num_threads(MP_PROC_NUM);
  #pragma omp parallel for reduction(+:error, n_meas)
#endif
  for (int i = 0; i < total_points; ++i)
  {
    const VisualPoint *pt = visual_submap->voxel_points[i];
    if (!pt) continue;
    const int scale = 1 << (level + visual_submap->search_levels[i]);
    const float inv_scale = 1.0f / scale;
    const V3D pf = rot * pt->pos_ + pos;
    PatchSampler patch;
    if (!patch.project(img, cam->world2cam(pf), scale, patch_size, patch_size_half)) continue;

    MD(2, 3) Jdpi;
    computeProjectionJacobian(pf, Jdpi);
    M3D p_hat;
    p_hat << SKEW_SYM_MATRX(pf);

    const auto &reference = visual_submap->warp_patch[i];
    const double inv_ref_expo = visual_submap->inv_expo_list[i];
    float patch_error = 0.0f;
    for (int x = 0; x < patch_size; ++x)
    {
      const uint8_t *pixel = patch.first + x * patch.dy;
      for (int y = 0; y < patch_size; ++y, pixel += scale)
      {
        MD(1, 2) Jimg = patch.gradient(pixel);
        Jimg = Jimg * candidate.inv_expo_time;
        Jimg = Jimg * inv_scale;
        const MD(1, 3) Jdphi = Jimg * Jdpi * p_hat;
        const MD(1, 3) Jdp = -Jimg * Jdpi;
        const MD(1, 3) JdR = Jdphi * Jdphi_dR + Jdp * Jdp_dR;
        const MD(1, 3) Jdt = Jdp * rot;

        const int offset = x * patch_size + y;
        const int row = i * patch_size_total + offset;
        const double cur_value = patch.sample(pixel);
        const double res = candidate.inv_expo_time * cur_value - inv_ref_expo * reference[patch_size_total * level + offset];
        obs.residual(row) = res;
        patch_error += res * res;
        ++n_meas;
        obs.H.block<1, 6>(row, 0) << JdR, Jdt;
        if (exposure_estimate_en) obs.H(row, 6) = cur_value;
      }
    }
    visual_submap->errors[i] = patch_error;
    error += patch_error;
  }
  if (n_meas == 0) return false;
  obs.meanSquaredError = error / n_meas;
  return true;
}
