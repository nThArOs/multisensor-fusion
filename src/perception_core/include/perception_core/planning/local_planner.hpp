/// @file local_planner.hpp
/// @brief Planificateur local réactif : choisit une vitesse sûre vers le but courant.
#pragma once

#include "perception_core/mapping/voxel_map.hpp"

namespace perception::planning {

struct LocalPlannerParams {
  double max_speed{2.0};        ///< m/s
  double horizon{5.0};          ///< m, longueur des directions candidates testées
  double min_free_length{1.0};  ///< m, une direction plus courte est rejetée
  double braking_gain{0.6};     ///< vitesse ≤ gain · distance libre (freinage avant obstacle)
  int yaw_samples{24};          ///< directions candidates dans le plan horizontal
  double pitch_step_deg{15.0};  ///< pas en élévation
  int pitch_samples{2};         ///< de chaque côté de l'élévation du but
  double weight_goal{1.0};      ///< progression vers le but du point atteignable
  double weight_free{0.3};      ///< longueur libre devant soi
  double weight_smooth{0.8};    ///< continuité avec la vitesse actuelle (évite d'osciller)
  double goal_tolerance{0.3};   ///< m, en deçà on s'arrête
};

struct VelocityCommand {
  Vec3 velocity{Vec3::Zero()};
  bool blocked{false};    ///< aucune direction sûre : vol stationnaire
  double free_length{0};  ///< m, distance libre dans la direction choisie
};

/// @brief Échantillonne un éventail de directions autour du but, mesure la distance
///        libre de chacune dans la carte gonflée et retient la meilleure.
///
/// Approche volontairement simple et déterministe (type « vector field histogram » 3D) :
/// pas de minimum local profond attendu ici car le but courant est un point de passage
/// proche d'une mission d'inspection.
class LocalPlanner {
 public:
  explicit LocalPlanner(const LocalPlannerParams& params = {}) : params_(params) {}

  VelocityCommand plan(const Vec3& position, const Vec3& current_velocity, const Vec3& goal,
                       const mapping::VoxelMap& map) const;

  const LocalPlannerParams& params() const { return params_; }

 private:
  /// Distance libre depuis `start` dans `dir`, jusqu'à `max_length`. Si le départ est
  /// dans la zone gonflée, on autorise à la traverser pour en sortir (jamais un obstacle).
  double freeLength(const Vec3& start, const Vec3& dir, double max_length,
                    const mapping::VoxelMap& map) const;

  LocalPlannerParams params_;
};

}  // namespace perception::planning
