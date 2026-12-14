/// @file anomaly_mapper.hpp
/// @brief Géolocalisation 3D des points chauds infrarouges à l'aide de la carte.
#pragma once

#include <optional>
#include <vector>

#include "perception_core/common/sensor_data.hpp"
#include "perception_core/mapping/voxel_map.hpp"

namespace perception::inspection {

/// Observation d'un point chaud par la caméra infrarouge.
struct HotspotObservation {
  Time stamp{0};
  Pose world_T_camera{Pose::Identity()};  ///< repère corps de la caméra
  BearingDetection detection;
};

/// Anomalie thermique localisée sur la structure.
struct Anomaly {
  int id{0};
  Vec3 position{Vec3::Zero()};  ///< moyenne des géolocalisations (repère monde)
  double peak_value{0};         ///< valeur maximale observée (K)
  int observations{0};
  Time first_seen{0}, last_seen{0};
  bool confirmed{false};
};

struct AnomalyMapperParams {
  double max_range{40.0};       ///< m, portée du lancer de rayon
  double merge_radius{1.0};     ///< m, deux géolocalisations plus proches = même anomalie
  int confirm_observations{3};  ///< vues nécessaires pour confirmer (rejette les reflets)
  /// Angle d'incidence maximal entre la visée et la normale de la surface : les visées
  /// rasantes (arêtes, coins) donnent des géolocalisations très imprécises.
  double max_incidence_deg{60.0};
};

/// @brief Lance le rayon de chaque point chaud dans la carte d'occupation : le premier
///        voxel occupé donne la position 3D sur la surface ; les observations proches
///        sont fusionnées en une anomalie (moyenne incrémentale). Les visées rasantes
///        ou tombant sur une arête (normale non définie) sont ignorées.
class AnomalyMapper {
 public:
  explicit AnomalyMapper(const AnomalyMapperParams& params = {}) : params_(params) {}

  /// @return la position géolocalisée, ou nullopt si le rayon ne touche rien.
  std::optional<Vec3> geolocate(const HotspotObservation& obs, const mapping::VoxelMap& map) const;

  /// @brief Géolocalise et fusionne ; renvoie l'id de l'anomalie mise à jour (ou -1).
  int addObservation(const HotspotObservation& obs, const mapping::VoxelMap& map);

  const std::vector<Anomaly>& anomalies() const { return anomalies_; }
  std::vector<Anomaly> confirmed() const;

 private:
  AnomalyMapperParams params_;
  std::vector<Anomaly> anomalies_;
  int next_id_{1};
};

}  // namespace perception::inspection
