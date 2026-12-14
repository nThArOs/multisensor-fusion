/// @file voxel_map.cpp
#include "perception_core/mapping/voxel_map.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>

#include "perception_core/lidar/voxel_key.hpp"

namespace perception::mapping {

VoxelMap::VoxelMap(const VoxelMapParams& params)
    : params_(params), inv_resolution_(1.0 / params.resolution) {
  // Décalages (en voxels) couverts par la sphère d'inflation.
  const int r = static_cast<int>(std::ceil(params_.inflation_radius * inv_resolution_));
  const double r2 = std::pow(params_.inflation_radius * inv_resolution_ + 0.5, 2);
  for (int dx = -r; dx <= r; ++dx)
    for (int dy = -r; dy <= r; ++dy)
      for (int dz = -r; dz <= r; ++dz)
        if (dx * dx + dy * dy + dz * dz <= r2) inflation_offsets_.push_back({dx, dy, dz});
}

std::int64_t VoxelMap::key(const VoxelIndex& i) { return lidar::voxelKey(i.x, i.y, i.z); }

VoxelIndex VoxelMap::indexOf(const Vec3& p) const {
  return {static_cast<int>(std::floor(p.x() * inv_resolution_)),
          static_cast<int>(std::floor(p.y() * inv_resolution_)),
          static_cast<int>(std::floor(p.z() * inv_resolution_))};
}

Vec3 VoxelMap::centerOf(const VoxelIndex& i) const {
  return (Vec3(i.x, i.y, i.z) + Vec3::Constant(0.5)) * params_.resolution;
}

void VoxelMap::setInflation(const VoxelIndex& c, int delta) {
  for (const auto& o : inflation_offsets_) {
    const std::int64_t k = key({c.x + o.x, c.y + o.y, c.z + o.z});
    int& count = inflation_count_[k];
    count += delta;
    if (count <= 0) inflation_count_.erase(k);
  }
}

void VoxelMap::update(const VoxelIndex& i, float delta) {
  float& l = log_odds_[key(i)];
  const bool was_occupied = l > params_.occupied_threshold;
  l = std::clamp(l + delta, params_.log_odds_min, params_.log_odds_max);
  const bool is_occupied = l > params_.occupied_threshold;
  if (is_occupied == was_occupied) return;
  // Changement d'état : on met à jour la carte gonflée et le compteur.
  setInflation(i, is_occupied ? +1 : -1);
  occupied_count_ += is_occupied ? 1 : -1;
}

template <class Visit>
void VoxelMap::traverse(const Vec3& a, const Vec3& b, Visit&& visit) const {
  const Vec3 d = b - a;
  const double length = d.norm();
  if (length < 1e-9) return;
  const Vec3 dir = d / length;

  VoxelIndex cell = indexOf(a);
  const VoxelIndex last = indexOf(b);
  int step[3];
  double t_max[3], t_delta[3];
  const double inf = std::numeric_limits<double>::infinity();
  for (int k = 0; k < 3; ++k) {
    const int c = k == 0 ? cell.x : (k == 1 ? cell.y : cell.z);
    if (dir(k) > 0) {
      step[k] = 1;
      t_max[k] = ((c + 1) * params_.resolution - a(k)) / dir(k);
    } else if (dir(k) < 0) {
      step[k] = -1;
      t_max[k] = (c * params_.resolution - a(k)) / dir(k);
    } else {
      step[k] = 0;
      t_max[k] = inf;
    }
    t_delta[k] = step[k] != 0 ? params_.resolution / std::abs(dir(k)) : inf;
  }

  double t_entry = 0.0;
  // Borne de sécurité sur le nombre de voxels visités.
  const int max_steps = static_cast<int>(3 * length * inv_resolution_) + 3;
  for (int n = 0; n < max_steps && !(cell == last); ++n) {
    if (!visit(cell, t_entry)) return;
    const int k =
        t_max[0] < t_max[1] ? (t_max[0] < t_max[2] ? 0 : 2) : (t_max[1] < t_max[2] ? 1 : 2);
    t_entry = t_max[k];
    if (t_entry > length) return;
    t_max[k] += t_delta[k];
    (k == 0 ? cell.x : (k == 1 ? cell.y : cell.z)) += step[k];
  }
}

void VoxelMap::insertScan(const Vec3& origin, const std::vector<Vec3>& points) {
  scan_.clear();
  for (const Vec3& p : points) {
    const Vec3 d = p - origin;
    const double range = d.norm();
    if (range < 1e-6) continue;
    const bool hit = range <= params_.max_range;
    const Vec3 end = hit ? p : origin + d * (params_.max_range / range);
    traverse(origin, end, [&](const VoxelIndex& c, double) {
      scan_.try_emplace(key(c), c, false);  // n'écrase pas un retour déjà vu
      return true;
    });
    if (hit) {
      const VoxelIndex i = indexOf(end);
      scan_[key(i)] = {i, true};
    }
  }
  for (const auto& [k, voxel] : scan_) {
    update(voxel.first, voxel.second ? params_.log_odds_hit : params_.log_odds_miss);
  }
}

void VoxelMap::insertHits(const std::vector<Vec3>& points, float weight) {
  for (const Vec3& p : points) update(indexOf(p), weight * params_.log_odds_hit);
}

bool VoxelMap::isOccupied(const Vec3& p) const {
  const auto it = log_odds_.find(key(indexOf(p)));
  return it != log_odds_.end() && it->second > params_.occupied_threshold;
}

bool VoxelMap::isKnownFree(const Vec3& p) const {
  const auto it = log_odds_.find(key(indexOf(p)));
  return it != log_odds_.end() && it->second < 0.0f;
}

bool VoxelMap::isInflated(const Vec3& p) const {
  return inflation_count_.count(key(indexOf(p))) > 0;
}

double VoxelMap::clearance(const Vec3& p) const {
  const double far = params_.inflation_radius + params_.resolution;
  if (!isInflated(p)) return far;
  const VoxelIndex c = indexOf(p);
  double best = far;
  for (const auto& o : inflation_offsets_) {
    const VoxelIndex n{c.x + o.x, c.y + o.y, c.z + o.z};
    const auto it = log_odds_.find(key(n));
    if (it != log_odds_.end() && it->second > params_.occupied_threshold) {
      best = std::min(best, (centerOf(n) - p).norm());
    }
  }
  return best;
}

std::optional<Vec3> VoxelMap::surfaceNormal(const Vec3& p, int radius_voxels,
                                            double max_planarity_ratio) const {
  const VoxelIndex c = indexOf(p);
  std::vector<Vec3> neighbours;
  for (int dx = -radius_voxels; dx <= radius_voxels; ++dx)
    for (int dy = -radius_voxels; dy <= radius_voxels; ++dy)
      for (int dz = -radius_voxels; dz <= radius_voxels; ++dz) {
        const VoxelIndex n{c.x + dx, c.y + dy, c.z + dz};
        const auto it = log_odds_.find(key(n));
        if (it != log_odds_.end() && it->second > params_.occupied_threshold) {
          neighbours.push_back(centerOf(n));
        }
      }
  if (neighbours.size() < 6) return std::nullopt;

  Vec3 mean = Vec3::Zero();
  for (const auto& n : neighbours) mean += n;
  mean /= static_cast<double>(neighbours.size());
  Mat3 cov = Mat3::Zero();
  for (const auto& n : neighbours) cov += (n - mean) * (n - mean).transpose();
  const Eigen::SelfAdjointEigenSolver<Mat3> eig(cov);  // valeurs propres croissantes
  const Vec3 lambda = eig.eigenvalues();
  // Surface plane : la plus petite valeur propre est faible devant la médiane.
  if (lambda(0) > max_planarity_ratio * lambda(1)) return std::nullopt;
  return eig.eigenvectors().col(0).normalized();
}

std::optional<double> VoxelMap::raycast(const Vec3& origin, const Vec3& direction,
                                        double max_distance) const {
  std::optional<double> hit;
  const Vec3 dir = direction.normalized();
  traverse(origin, origin + dir * max_distance, [&](const VoxelIndex& c, double t) {
    const auto it = log_odds_.find(key(c));
    if (it != log_odds_.end() && it->second > params_.occupied_threshold) {
      hit = t;  // distance d'entrée dans le voxel : approximation de la surface
      return false;
    }
    return true;
  });
  return hit;
}

bool VoxelMap::segmentIsFree(const Vec3& a, const Vec3& b) const {
  bool free = !isInflated(b);
  if (!free) return false;
  traverse(a, b, [&](const VoxelIndex& c, double) {
    free = inflation_count_.count(key(c)) == 0;
    return free;
  });
  return free;
}

std::vector<Vec3> VoxelMap::occupiedCenters() const {
  std::vector<Vec3> centers;
  centers.reserve(occupied_count_);
  constexpr std::int64_t kOffset = std::int64_t{1} << 20;
  constexpr std::int64_t kMask = (std::int64_t{1} << 21) - 1;
  for (const auto& [k, l] : log_odds_) {
    if (l <= params_.occupied_threshold) continue;
    const VoxelIndex i{static_cast<int>(((k >> 42) & kMask) - kOffset),
                       static_cast<int>(((k >> 21) & kMask) - kOffset),
                       static_cast<int>((k & kMask) - kOffset)};
    centers.push_back(centerOf(i));
  }
  return centers;
}

}  // namespace perception::mapping
