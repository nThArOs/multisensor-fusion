/// @file euclidean_clusterer.cpp
#include "perception_core/lidar/euclidean_clusterer.hpp"

#include <cmath>
#include <queue>
#include <unordered_map>

#include "perception_core/lidar/voxel_key.hpp"

namespace perception::lidar {
namespace {

/// Grille de hachage : cellule de côté `cell_size` -> indices des points qu'elle contient.
class SpatialHash {
 public:
  SpatialHash(const std::vector<PointXYZI>& points, double cell_size) : inv_cell_(1.0 / cell_size) {
    cells_.reserve(points.size());
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
      cells_[keyOf(cellOf(points[i]))].push_back(i);
    }
  }

  Eigen::Vector3i cellOf(const PointXYZI& p) const {
    return {static_cast<int>(std::floor(p.x * inv_cell_)),
            static_cast<int>(std::floor(p.y * inv_cell_)),
            static_cast<int>(std::floor(p.z * inv_cell_))};
  }

  /// Appelle `visit(index)` pour chaque point des 27 cellules autour de `cell`.
  template <class Visit>
  void forEachNeighbour(const Eigen::Vector3i& cell, Visit&& visit) const {
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          const auto it = cells_.find(keyOf(cell + Eigen::Vector3i(dx, dy, dz)));
          if (it == cells_.end()) continue;
          for (const int j : it->second) visit(j);
        }
  }

 private:
  static std::int64_t keyOf(const Eigen::Vector3i& c) { return voxelKey(c.x(), c.y(), c.z()); }

  double inv_cell_;
  std::unordered_map<std::int64_t, std::vector<int>> cells_;
};

float squaredDistance(const PointXYZI& a, const PointXYZI& b) {
  const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
  return dx * dx + dy * dy + dz * dz;
}

}  // namespace

std::vector<LidarDetection> EuclideanClusterer::cluster(
    const std::vector<PointXYZI>& points) const {
  std::vector<LidarDetection> detections;
  if (points.empty()) return detections;

  const SpatialHash grid(points, params_.tolerance);
  const auto tol2 = static_cast<float>(params_.tolerance * params_.tolerance);
  std::vector<char> visited(points.size(), 0);
  std::vector<int> members;

  for (int seed = 0; seed < static_cast<int>(points.size()); ++seed) {
    if (visited[seed]) continue;
    // Croissance de région en largeur à partir du point germe.
    members.clear();
    std::queue<int> frontier;
    frontier.push(seed);
    visited[seed] = 1;
    while (!frontier.empty()) {
      const int i = frontier.front();
      frontier.pop();
      members.push_back(i);
      grid.forEachNeighbour(grid.cellOf(points[i]), [&](int j) {
        if (!visited[j] && squaredDistance(points[i], points[j]) <= tol2) {
          visited[j] = 1;
          frontier.push(j);
        }
      });
    }

    const int n = static_cast<int>(members.size());
    if (n < params_.min_points || n > params_.max_points) continue;
    LidarDetection det = describe(points, members);
    if (det.size.maxCoeff() <= params_.max_extent) detections.push_back(det);
  }
  return detections;
}

LidarDetection EuclideanClusterer::describe(const std::vector<PointXYZI>& points,
                                            const std::vector<int>& members) const {
  Vec3 lo = Vec3::Constant(1e30), hi = Vec3::Constant(-1e30), sum = Vec3::Zero();
  for (const int idx : members) {
    const Vec3 p(points[idx].x, points[idx].y, points[idx].z);
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
    sum += p;
  }
  const double n = static_cast<double>(members.size());

  LidarDetection det;
  det.centroid = sum / n;
  det.size = hi - lo;
  det.num_points = static_cast<int>(members.size());

  Mat3 scatter = Mat3::Zero();
  for (const int idx : members) {
    const Vec3 d = Vec3(points[idx].x, points[idx].y, points[idx].z) - det.centroid;
    scatter += d * d.transpose();
  }
  // Incertitude du centroïde = dispersion / n² + plancher : un objet n'est vu que
  // d'un côté, son centroïde est donc biaisé vers le capteur.
  const double floor2 = params_.centroid_sigma_floor * params_.centroid_sigma_floor;
  det.covariance = scatter / (n * n) + Mat3::Identity() * floor2;
  return det;
}

}  // namespace perception::lidar
