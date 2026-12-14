/// @file obstacle_avoider.hpp
/// @brief Choix d'un cap libre à partir des points lidar et des objets mobiles.
#pragma once

#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::nav {

/// Objet mobile dans le repère du porteur ; la vitesse est celle au sol.
struct MovingObstacle {
  Vec3 position{Vec3::Zero()};
  Vec3 velocity{Vec3::Zero()};
};

struct AvoiderParams {
  double robot_radius{1.8};   ///< m
  double margin{0.7};         ///< m, distance de sécurité latérale
  double lookahead{15.0};     ///< m, au-delà la voie est considérée libre
  double stop_distance{2.5};  ///< m de voie libre en dessous desquels on pivote sur place
  double cruise_speed{1.5};   ///< m/s
  double max_yaw_rate{0.8};   ///< rad/s
  double horizon_s{3.0};      ///< anticipation des objets mobiles
};

struct Command {
  double speed{0.0};      ///< m/s
  double yaw_rate{0.0};   ///< rad/s
  double heading{0.0};    ///< rad, cap retenu relatif au porteur
  double clearance{0.0};  ///< m de voie libre sur ce cap
};

/// @brief Évitement réactif : on évalue un éventail de caps et on garde le meilleur compromis
/// entre voie libre, écart au cap voulu et stabilité (pas d'hésitation gauche/droite).
class ObstacleAvoider {
 public:
  explicit ObstacleAvoider(const AvoiderParams& params = {}) : params_(params) {}

  /// @param points obstacles fixes dans le repère du porteur (sol déjà retiré).
  /// @param goal_heading cap voulu, relatif au porteur.
  Command update(const std::vector<Vec3>& points, const std::vector<MovingObstacle>& movers,
                 double goal_heading);

 private:
  double clearance(const std::vector<Vec3>& points, const std::vector<MovingObstacle>& movers,
                   double heading) const;

  AvoiderParams params_;
  double previous_heading_{0.0};
};

}  // namespace perception::nav
