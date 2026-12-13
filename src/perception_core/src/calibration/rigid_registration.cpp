/// @file rigid_registration.cpp
#include "perception_core/calibration/rigid_registration.hpp"

#include <Eigen/SVD>
#include <cmath>
#include <random>

namespace perception::calib {
namespace {

Eigen::Matrix3Xd toMatrix(const std::vector<Vec3>& points) {
  Eigen::Matrix3Xd m(3, points.size());
  for (std::size_t i = 0; i < points.size(); ++i) m.col(i) = points[i];
  return m;
}

/// Vrai si les points couvrent au moins deux directions (non colinéaires).
bool isWellConditioned(const std::vector<Vec3>& points) {
  if (points.size() < 3) return false;
  Eigen::Matrix3Xd centered = toMatrix(points);
  centered.colwise() -= centered.rowwise().mean();
  const Vec3 s = Eigen::JacobiSVD<Eigen::Matrix3Xd>(centered).singularValues();
  return s(1) > 1e-6 * std::max(1.0, s(0));
}

double residual(const Pose& transform, const Vec3& src, const Vec3& dst) {
  return (transform * src - dst).norm();
}

}  // namespace

std::optional<RigidFit> fitRigid(const std::vector<Vec3>& src, const std::vector<Vec3>& dst) {
  if (src.size() != dst.size() || !isWellConditioned(src)) return std::nullopt;

  RigidFit fit;
  fit.transform.matrix() = Eigen::umeyama(toMatrix(src), toMatrix(dst), /*with_scaling=*/false);
  double sum_sq = 0;
  for (std::size_t i = 0; i < src.size(); ++i) {
    sum_sq += std::pow(residual(fit.transform, src[i], dst[i]), 2);
  }
  fit.rmse = std::sqrt(sum_sq / static_cast<double>(src.size()));
  fit.num_inliers = src.size();
  return fit;
}

std::optional<RigidFit> fitRigidRansac(const std::vector<Vec3>& src, const std::vector<Vec3>& dst,
                                       const RansacOptions& options) {
  const std::size_t n = src.size();
  if (n != dst.size() || n < 3) return std::nullopt;

  std::mt19937 rng(options.seed);
  std::uniform_int_distribution<std::size_t> pick(0, n - 1);
  std::vector<std::size_t> best_inliers;

  for (int it = 0; it < options.iterations && best_inliers.size() < n; ++it) {
    const std::size_t i = pick(rng), j = pick(rng), k = pick(rng);
    if (i == j || j == k || i == k) continue;
    const auto hypothesis = fitRigid({src[i], src[j], src[k]}, {dst[i], dst[j], dst[k]});
    if (!hypothesis) continue;

    std::vector<std::size_t> inliers;
    for (std::size_t m = 0; m < n; ++m) {
      if (residual(hypothesis->transform, src[m], dst[m]) < options.inlier_threshold) {
        inliers.push_back(m);
      }
    }
    if (inliers.size() > best_inliers.size()) best_inliers = std::move(inliers);
  }
  if (best_inliers.size() < 3) return std::nullopt;

  // Affinage par moindres carrés sur l'ensemble des inliers.
  std::vector<Vec3> s, d;
  for (const std::size_t idx : best_inliers) {
    s.push_back(src[idx]);
    d.push_back(dst[idx]);
  }
  auto fit = fitRigid(s, d);
  if (fit) fit->num_inliers = best_inliers.size();
  return fit;
}

}  // namespace perception::calib
