/// @file radar_simulator.cpp
#include "perception_core/radar/radar_simulator.hpp"

#include <algorithm>
#include <cmath>

namespace perception::radar {
namespace {

/// Vrai si un autre objet, plus proche, masque la ligne de visée.
bool isOccluded(const Pose& world_T_radar, const Vec3& radar_velocity,
                const std::vector<SimTarget>& targets, std::size_t index, const RadarDetection& d) {
  for (std::size_t i = 0; i < targets.size(); ++i) {
    if (i == index || targets[i].radius_m <= 0.0) continue;
    const RadarDetection o =
        idealMeasurement(world_T_radar, radar_velocity, targets[i].position, targets[i].velocity);
    if (o.range + targets[i].radius_m >= d.range) continue;
    const double half_angle = std::atan2(targets[i].radius_m, o.range);
    if (std::abs(std::remainder(o.azimuth - d.azimuth, 2.0 * M_PI)) < half_angle) return true;
  }
  return false;
}

}  // namespace

RadarSimulator::RadarSimulator(const RadarParams& params, unsigned seed)
    : params_(params), rng_(seed) {}

std::vector<RadarDetection> RadarSimulator::scan(const Pose& world_T_radar,
                                                 const Vec3& radar_velocity,
                                                 const std::vector<SimTarget>& targets,
                                                 bool add_noise) {
  std::vector<RadarDetection> detections;
  for (std::size_t i = 0; i < targets.size(); ++i) {
    const SimTarget& target = targets[i];
    RadarDetection d =
        idealMeasurement(world_T_radar, radar_velocity, target.position, target.velocity);
    if (!inFieldOfView(params_, d)) continue;
    if (hiddenByScene(d, target.radius_m)) continue;
    d.snr_db = snrDb(params_, d.range, target.rcs_m2);
    if (params_.occlusion_loss_db > 0.0 &&
        isOccluded(world_T_radar, radar_velocity, targets, i, d)) {
      d.snr_db -= params_.occlusion_loss_db;
    }

    if (!add_noise) {
      if (d.snr_db >= params_.min_snr_db) detections.push_back(d);
      continue;
    }
    if (uniform_(rng_) > detectionProbability(params_, d.snr_db)) continue;  // non-détection
    addExtent(d, target.radius_m);
    addNoise(d);
    detections.push_back(d);
  }
  if (add_noise) appendClutter(detections);
  return detections;
}

bool RadarSimulator::hiddenByScene(const RadarDetection& d, double radius_m) const {
  const int n = static_cast<int>(scene_range_.size());
  if (n == 0) return false;
  const int bin = static_cast<int>(std::floor((d.azimuth + M_PI) / (2.0 * M_PI) * n));
  // La cible elle-même et son voisinage immédiat ne la masquent pas.
  const double limit = d.range - radius_m - 1.0;
  int closer = 0;  // deux bacs sur trois : un poteau ne masque pas, un mur si
  for (int k = -1; k <= 1; ++k) closer += scene_range_[((bin + k) % n + n) % n] < limit;
  return closer >= 2;
}

void RadarSimulator::addExtent(RadarDetection& d, double radius_m) {
  if (radius_m <= 0.0) return;
  // L'écho vient d'un point quelconque de la face tournée vers le radar, pas du centre.
  d.azimuth += (uniform_(rng_) - 0.5) * radius_m / std::max(d.range, 1.0);
  d.range = std::max(d.range - uniform_(rng_) * radius_m, 0.1);
}

void RadarSimulator::addNoise(RadarDetection& d) {
  d.range += params_.sigma_range * gauss_(rng_);
  d.azimuth += params_.sigma_azimuth * gauss_(rng_);
  d.elevation += params_.sigma_elevation * gauss_(rng_);
  d.range_rate += params_.sigma_range_rate * gauss_(rng_);
}

void RadarSimulator::appendClutter(std::vector<RadarDetection>& detections) {
  if (params_.clutter_per_scan <= 0) return;
  std::poisson_distribution<int> count(params_.clutter_per_scan);
  for (int i = count(rng_); i > 0; --i) {
    RadarDetection c;
    c.range = params_.max_range * std::sqrt(uniform_(rng_));  // uniforme en surface
    c.azimuth = (uniform_(rng_) - 0.5) * params_.fov_azimuth;
    c.elevation = (uniform_(rng_) - 0.5) * params_.fov_elevation;
    c.range_rate = 5.0 * params_.sigma_range_rate * gauss_(rng_);
    c.snr_db = params_.min_snr_db + 3.0 * uniform_(rng_);
    detections.push_back(c);
  }
}

}  // namespace perception::radar
