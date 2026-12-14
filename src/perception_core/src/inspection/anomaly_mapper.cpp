/// @file anomaly_mapper.cpp
#include "perception_core/inspection/anomaly_mapper.hpp"

#include <algorithm>
#include <limits>

#include "perception_core/common/geometry.hpp"

namespace perception::inspection {

std::optional<Vec3> AnomalyMapper::geolocate(const HotspotObservation& obs,
                                             const mapping::VoxelMap& map) const {
  const Vec3 dir_camera = sphericalToCartesian(1.0, obs.detection.azimuth, obs.detection.elevation);
  const Vec3 origin = obs.world_T_camera.translation();
  const Vec3 dir_world = obs.world_T_camera.linear() * dir_camera;
  const auto distance = map.raycast(origin, dir_world, params_.max_range);
  if (!distance) return std::nullopt;
  // Point d'entrée dans le voxel + demi-voxel : centre de la surface observée.
  const Vec3 hit = origin + dir_world * (*distance + 0.5 * map.params().resolution);

  // Le rayon doit arriver par de l'espace observé libre : sinon il s'est faufilé entre
  // deux voxels d'une paroi vue en rasant et touche l'intérieur d'une structure.
  if (!map.isKnownFree(origin + dir_world * (*distance - 0.5 * map.params().resolution))) {
    return std::nullopt;
  }
  // Qualité géométrique : surface localement plane et visée pas trop rasante.
  const auto normal = map.surfaceNormal(hit);
  if (!normal) return std::nullopt;
  const double cos_incidence = std::abs(normal->dot(dir_world));
  if (cos_incidence < std::cos(params_.max_incidence_deg * kPi / 180.0)) return std::nullopt;
  return hit;
}

int AnomalyMapper::addObservation(const HotspotObservation& obs, const mapping::VoxelMap& map) {
  const auto p = geolocate(obs, map);
  if (!p) return -1;

  // Anomalie existante la plus proche dans le rayon de fusion.
  Anomaly* nearest = nullptr;
  double best = params_.merge_radius;
  for (auto& a : anomalies_) {
    const double d = (a.position - *p).norm();
    if (d < best) {
      best = d;
      nearest = &a;
    }
  }
  if (!nearest) {
    anomalies_.push_back(
        {next_id_++, *p, obs.detection.peak_value, 0, obs.stamp, obs.stamp, false});
    nearest = &anomalies_.back();
  }
  Anomaly& a = *nearest;
  ++a.observations;
  a.position += (*p - a.position) / a.observations;  // moyenne incrémentale
  a.peak_value = std::max(a.peak_value, obs.detection.peak_value);
  a.last_seen = obs.stamp;
  a.confirmed = a.observations >= params_.confirm_observations;
  return a.id;
}

std::vector<Anomaly> AnomalyMapper::confirmed() const {
  std::vector<Anomaly> out;
  std::copy_if(anomalies_.begin(), anomalies_.end(), std::back_inserter(out),
               [](const Anomaly& a) { return a.confirmed; });
  return out;
}

}  // namespace perception::inspection
