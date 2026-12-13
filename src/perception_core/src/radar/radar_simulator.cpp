/// @file radar_simulator.cpp
#include "perception_core/radar/radar_simulator.hpp"

#include <cmath>

namespace perception::radar {

RadarSimulator::RadarSimulator(const RadarParams& params, unsigned seed)
    : params_(params), rng_(seed) {}

std::vector<RadarDetection> RadarSimulator::scan(const Pose& world_T_radar,
                                                 const Vec3& radar_velocity,
                                                 const std::vector<SimTarget>& targets,
                                                 bool add_noise) {
  std::vector<RadarDetection> detections;
  for (const auto& target : targets) {
    RadarDetection d =
        idealMeasurement(world_T_radar, radar_velocity, target.position, target.velocity);
    if (!inFieldOfView(params_, d)) continue;
    d.snr_db = snrDb(params_, d.range, target.rcs_m2);

    if (!add_noise) {
      if (d.snr_db >= params_.min_snr_db) detections.push_back(d);
      continue;
    }
    if (uniform_(rng_) > detectionProbability(params_, d.snr_db)) continue;  // non-détection
    addNoise(d);
    detections.push_back(d);
  }
  if (add_noise) appendClutter(detections);
  return detections;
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
