/// @file cpu_preprocessor.cpp
#include "perception_core/lidar/cpu_preprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

#include "perception_core/lidar/voxel_key.hpp"

namespace perception::lidar {
namespace {

/// Accumulateur des points d'un voxel (double précision pour la moyenne).
struct VoxelAccumulator {
  double x{0}, y{0}, z{0}, intensity{0};
  int count{0};

  void add(const Eigen::Vector3f& p, float i) {
    x += p.x();
    y += p.y();
    z += p.z();
    intensity += i;
    ++count;
  }
  PointXYZI mean() const {
    const double n = count;
    return {static_cast<float>(x / n), static_cast<float>(y / n), static_cast<float>(z / n),
            static_cast<float>(intensity / n)};
  }
};

}  // namespace

std::vector<PointXYZI> CpuPreprocessor::process(const std::vector<PointXYZI>& cloud_sensor,
                                                const Pose& out_T_sensor) {
  const Eigen::Matrix3f rotation = out_T_sensor.linear().cast<float>();
  const Eigen::Vector3f translation = out_T_sensor.translation().cast<float>();
  const auto min_r2 = static_cast<float>(params_.min_range * params_.min_range);
  const auto max_r2 = static_cast<float>(params_.max_range * params_.max_range);
  const bool use_voxels = params_.voxel_size > 0;
  const auto inv_voxel = static_cast<float>(use_voxels ? 1.0 / params_.voxel_size : 1.0);

  std::vector<PointXYZI> kept;
  std::unordered_map<std::int64_t, VoxelAccumulator> voxels;
  if (use_voxels) voxels.reserve(cloud_sensor.size() / 4 + 1);

  for (const auto& pt : cloud_sensor) {
    const float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
    if (!std::isfinite(r2) || r2 < min_r2 || r2 > max_r2) continue;
    const Eigen::Vector3f q = rotation * Eigen::Vector3f(pt.x, pt.y, pt.z) + translation;
    if (q.z() < params_.min_z || q.z() > params_.max_z) continue;

    if (!use_voxels) {
      kept.push_back({q.x(), q.y(), q.z(), pt.intensity});
      continue;
    }
    const std::int64_t key = voxelKey(static_cast<std::int64_t>(std::floor(q.x() * inv_voxel)),
                                      static_cast<std::int64_t>(std::floor(q.y() * inv_voxel)),
                                      static_cast<std::int64_t>(std::floor(q.z() * inv_voxel)));
    voxels[key].add(q, pt.intensity);
  }
  if (!use_voxels) return kept;

  // Tri par clé : même ordre de sortie que l'implémentation CUDA.
  std::vector<std::pair<std::int64_t, VoxelAccumulator>> sorted(voxels.begin(), voxels.end());
  std::sort(sorted.begin(), sorted.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  kept.reserve(sorted.size());
  for (const auto& entry : sorted) kept.push_back(entry.second.mean());
  return kept;
}

}  // namespace perception::lidar
