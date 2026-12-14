/// @file mission.hpp
/// @brief Mission d'inspection : suite de points de passage avec cap imposé.
#pragma once

#include <optional>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::planning {

struct Waypoint {
  Vec3 position{Vec3::Zero()};
  double yaw{0};     ///< rad, cap ENU à tenir (caméra pointée vers la structure)
  double hold_s{0};  ///< s, temps de stationnement une fois atteint
};

/// @brief Génère une inspection en orbites autour d'une structure.
///
/// Décollage à la verticale du point de départ, puis une orbite par altitude
/// (caméra tournée vers le centre), puis retour au-dessus du point de départ.
/// @param points_per_orbit nombre de points de passage par tour
std::vector<Waypoint> makeOrbitInspection(const Vec3& home, const Vec3& structure_center,
                                          double radius, const std::vector<double>& altitudes,
                                          int points_per_orbit, double hold_s = 1.0);

/// @brief Enchaîne les points de passage.
///
/// Un point non atteint après `waypoint_timeout_s` est sauté ; après
/// `max_consecutive_timeouts` sauts d'affilée le drone est considéré bloqué et la
/// mission est abandonnée.
class MissionManager {
 public:
  MissionManager(std::vector<Waypoint> waypoints, double acceptance_radius = 0.6,
                 double waypoint_timeout_s = 60.0, int max_consecutive_timeouts = 3);

  /// @brief Met à jour la progression ; renvoie le point de passage courant (nullptr = fini).
  const Waypoint* update(const Vec3& position, Time now);

  const Waypoint* current() const;
  bool finished() const { return aborted_ || index_ >= waypoints_.size(); }
  bool aborted() const { return aborted_; }
  /// Vrai seulement si tous les points ont été atteints : un point sauté n'a pas été inspecté.
  bool completed() const { return index_ >= waypoints_.size() && skipped_ == 0; }
  std::size_t skipped() const { return skipped_; }  ///< points sautés faute de temps
  std::size_t index() const { return index_; }
  const std::vector<Waypoint>& waypoints() const { return waypoints_; }

 private:
  std::vector<Waypoint> waypoints_;
  double acceptance_;
  double timeout_s_;
  int max_consecutive_timeouts_;
  int consecutive_timeouts_{0};
  std::size_t skipped_{0};
  bool aborted_{false};
  std::optional<Time> waypoint_start_;
  std::size_t index_{0};
  bool holding_{false};
  Time hold_start_{0};
};

}  // namespace perception::planning
