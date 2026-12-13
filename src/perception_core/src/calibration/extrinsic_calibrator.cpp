/// @file extrinsic_calibrator.cpp
#include "perception_core/calibration/extrinsic_calibrator.hpp"

#include <algorithm>
#include <limits>

#include "perception_core/common/geometry.hpp"

namespace perception::calib {
namespace {

/// Indice du point de `candidates` le plus proche de `query`, et les deux plus petites distances.
struct NearestResult {
  std::size_t index{0};
  double best{std::numeric_limits<double>::infinity()};
  double second{std::numeric_limits<double>::infinity()};
};

template <class Project>
NearestResult nearest(const Vec3& query, const std::vector<Vec3>& candidates, Project&& project) {
  NearestResult r;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const double d = (project(candidates[i]) - query).norm();
    if (d < r.best) {
      r.second = r.best;
      r.best = d;
      r.index = i;
    } else if (d < r.second) {
      r.second = d;
    }
  }
  return r;
}

}  // namespace

ExtrinsicCalibrator::ExtrinsicCalibrator(const Pose& initial_b_T_a,
                                         const ExtrinsicCalibratorOptions& options)
    : initial_guess_(initial_b_T_a), options_(options) {}

std::size_t ExtrinsicCalibrator::addScan(const std::vector<Vec3>& points_a,
                                         const std::vector<Vec3>& points_b) {
  scans_.emplace_back(points_a, points_b);
  return associate(scans_.back(), initial_guess_, options_.gating_radius);
}

std::size_t ExtrinsicCalibrator::associate(const Scan& scan, const Pose& guess, double gate) {
  const auto& [points_a, points_b] = scan;
  const auto identity = [](const Vec3& p) { return p; };
  const auto to_b = [&guess](const Vec3& p) { return guess * p; };

  std::size_t added = 0;
  for (std::size_t ia = 0; ia < points_a.size(); ++ia) {
    // A -> B : candidat le plus proche, dans le rayon et sans ambiguïté.
    const NearestResult fwd = nearest(guess * points_a[ia], points_b, identity);
    if (fwd.best > gate || fwd.second < options_.ambiguity_ratio * fwd.best) continue;
    // B -> A : la cible B doit aussi désigner A (plus proche voisin mutuel).
    const NearestResult back = nearest(points_b[fwd.index], points_a, to_b);
    if (back.index != ia) continue;

    src_.push_back(points_a[ia]);
    dst_.push_back(points_b[fwd.index]);
    ++added;
  }
  return added;
}

void ExtrinsicCalibrator::associateAll(const Pose& guess, double gate) {
  src_.clear();
  dst_.clear();
  for (const auto& scan : scans_) associate(scan, guess, gate);
}

std::optional<RigidFit> ExtrinsicCalibrator::solve() {
  Pose guess = initial_guess_;
  double gate = options_.gating_radius;
  std::optional<RigidFit> best;

  for (int it = 0; it < options_.max_iterations; ++it) {
    associateAll(guess, gate);
    const auto fit = fitRigidRansac(src_, dst_, {options_.inlier_threshold});
    if (!fit) break;

    const double step = (fit->transform.translation() - guess.translation()).norm() +
                        rotationAngle(guess.linear(), fit->transform.linear());
    best = fit;
    guess = fit->transform;
    gate = std::max(3.0 * options_.inlier_threshold, 0.5 * gate);
    if (step < 1e-6) break;  // convergé
  }
  return best;
}

}  // namespace perception::calib
