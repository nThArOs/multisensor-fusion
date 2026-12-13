/// @file radar_model.cpp
#include "perception_core/radar/radar_model.hpp"

#include <algorithm>
#include <cmath>

namespace perception::radar {

double snrDb(const RadarParams& params, double range, double rcs_m2) {
  return params.snr_ref_db + 10.0 * std::log10(std::max(rcs_m2, 1e-6)) -
         40.0 * std::log10(std::max(range, 1e-3) / params.ref_range);
}

double detectionProbability(const RadarParams& params, double snr_db) {
  return 1.0 / (1.0 + std::exp(-(snr_db - params.min_snr_db) / 2.0));
}

bool inFieldOfView(const RadarParams& params, const RadarDetection& d) {
  return d.range <= params.max_range && std::abs(d.azimuth) <= 0.5 * params.fov_azimuth &&
         std::abs(d.elevation) <= 0.5 * params.fov_elevation;
}

RadarDetection idealMeasurement(const Pose& world_T_radar, const Vec3& radar_velocity,
                                const Vec3& target_position, const Vec3& target_velocity) {
  const Mat3 r_world_radar = world_T_radar.linear();
  const Vec3 rel_pos = r_world_radar.transpose() * (target_position - world_T_radar.translation());
  const Vec3 rel_vel = r_world_radar.transpose() * (target_velocity - radar_velocity);
  const Vec3 spherical = cartesianToSpherical(rel_pos);

  RadarDetection d;
  d.range = spherical(0);
  d.azimuth = spherical(1);
  d.elevation = spherical(2);
  // Vitesse radiale = projection de la vitesse relative sur la ligne de visée.
  d.range_rate = d.range > 1e-9 ? rel_pos.dot(rel_vel) / d.range : 0.0;
  return d;
}

}  // namespace perception::radar
