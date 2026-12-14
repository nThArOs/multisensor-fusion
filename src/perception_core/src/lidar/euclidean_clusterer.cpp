/// @file euclidean_clusterer.cpp
#include "perception_core/lidar/euclidean_clusterer.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_map>

#include "perception_core/lidar/voxel_key.hpp"

namespace perception::lidar {
namespace {

using Mat2 = Eigen::Matrix2d;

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

/// Centre d'un véhicule estimé à partir de ses seules faces visibles.
struct Box {
  Vec2 centre{Vec2::Zero()};
  Mat2 uncertainty{Mat2::Zero()};  ///< m², ajoutée pour la partie devinée
};

/// Ajustement en L (critère de proximité aux bords). Le lidar est supposé à l'aplomb de l'origine.
Box fitVehicle(const std::vector<PointXYZI>& points, const std::vector<int>& members) {
  constexpr double kStep = M_PI / 90.0;  // 2°
  constexpr double kWidth = 1.8;         // m, a priori d'un véhicule
  constexpr double kLength = 4.5;        // m
  double best = -1.0;
  Box box;
  std::vector<double> a(members.size()), b(members.size());
  for (double angle = 0.0; angle < M_PI / 2.0; angle += kStep) {
    const Vec2 e1(std::cos(angle), std::sin(angle)), e2(-e1.y(), e1.x());
    for (std::size_t i = 0; i < members.size(); ++i) {
      const Vec2 p(points[members[i]].x, points[members[i]].y);
      a[i] = p.dot(e1);
      b[i] = p.dot(e2);
    }
    const auto [a_lo, a_hi] = std::minmax_element(a.begin(), a.end());
    const auto [b_lo, b_hi] = std::minmax_element(b.begin(), b.end());
    double score = 0.0;
    for (std::size_t i = 0; i < members.size(); ++i) {
      const double d = std::min({a[i] - *a_lo, *a_hi - a[i], b[i] - *b_lo, *b_hi - b[i]});
      score += 1.0 / std::max(d, 0.05);
    }
    if (score <= best) continue;
    best = score;
    box = Box{};
    // Une face vue seule est mince : le reste du véhicule est derrière, à l'opposé du capteur.
    // Si l'autre côté a la taille d'une largeur, la face vue est l'avant ou l'arrière, et la
    // dimension manquante est la longueur.
    const auto complete = [&box](double lo, double hi, double other, const Vec2& axis) {
      const double mid = 0.5 * (lo + hi);
      const double extent = hi - lo;
      const double prior = (other >= 1.2 && other <= 2.4) ? kLength : kWidth;
      if (extent < prior && std::abs(mid) > 0.5 * extent) {
        const double shift = 0.5 * (prior - extent);
        box.uncertainty += 0.25 * shift * shift * axis * axis.transpose();
        return mid + std::copysign(shift, mid);
      }
      return mid;
    };
    const double width_a = *a_hi - *a_lo, width_b = *b_hi - *b_lo;
    box.centre = complete(*a_lo, *a_hi, width_b, e1) * e1;
    box.centre += complete(*b_lo, *b_hi, width_a, e2) * e2;
  }
  return box;
}

constexpr int kMinFreshPoints = 3;  // moins, et un point isolé ferait une preuve

}  // namespace

std::vector<LidarDetection> EuclideanClusterer::cluster(const std::vector<PointXYZI>& points,
                                                        const std::vector<Novelty>* novelty) const {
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
    if (det.size.maxCoeff() > params_.max_extent) continue;
    if (novelty) {
      // La part se calcule sur les seuls points jugeables : les toits ne diluent pas la preuve.
      int fresh = 0, known = 0;
      for (const int i : members) {
        if ((*novelty)[i] == Novelty::Fresh) ++fresh;
        if ((*novelty)[i] == Novelty::Known) ++known;
      }
      if (fresh >= kMinFreshPoints) det.moving_fraction = double(fresh) / (fresh + known);
    }
    detections.push_back(det);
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
  const double footprint = std::max(det.size.x(), det.size.y());
  if (params_.fit_box && footprint > 1.2 && footprint < 6.0) {
    const Box box = fitVehicle(points, members);
    det.centroid.head<2>() = box.centre;
    det.covariance.topLeftCorner<2, 2>() += box.uncertainty;
  }
  return det;
}

}  // namespace perception::lidar
