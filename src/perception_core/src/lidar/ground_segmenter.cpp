/// @file ground_segmenter.cpp
#include "perception_core/lidar/ground_segmenter.hpp"

#include <cmath>
#include <random>

#include "perception_core/common/geometry.hpp"

namespace perception::lidar {
namespace {

Vec3 toVec3(const PointXYZI& p) { return {p.x, p.y, p.z}; }

double distanceToPlane(const Eigen::Vector4d& plane, const PointXYZI& p) {
  return std::abs(plane.head<3>().dot(toVec3(p)) + plane(3));
}

}  // namespace

GroundSegmentation GroundSegmenter::segment(const std::vector<PointXYZI>& points) const {
  GroundSegmentation result;
  if (points.size() < 3) {
    result.obstacles = points;
    return result;
  }

  std::mt19937 rng(params_.seed);
  std::uniform_int_distribution<std::size_t> pick(0, points.size() - 1);
  const double min_normal_z = std::cos(params_.max_tilt_deg * kPi / 180.0);

  std::size_t best_count = 0;
  for (int it = 0; it < params_.iterations; ++it) {
    const Vec3 a = toVec3(points[pick(rng)]);
    const Vec3 b = toVec3(points[pick(rng)]);
    const Vec3 c = toVec3(points[pick(rng)]);
    Vec3 normal = (b - a).cross(c - a);
    if (normal.norm() < 1e-9) continue;  // points alignés
    normal.normalize();
    if (normal.z() < 0) normal = -normal;
    if (normal.z() < min_normal_z) continue;  // plan trop incliné pour être un sol

    const Eigen::Vector4d plane(normal.x(), normal.y(), normal.z(), -normal.dot(a));
    std::size_t count = 0;
    for (const auto& p : points) count += distanceToPlane(plane, p) < params_.distance_threshold;
    if (count > best_count) {
      best_count = count;
      result.plane = plane;
    }
  }

  for (const auto& p : points) {
    if (best_count > 0 && distanceToPlane(result.plane, p) < params_.distance_threshold) {
      ++result.num_ground;
    } else {
      result.obstacles.push_back(p);
    }
  }
  return result;
}

}  // namespace perception::lidar
