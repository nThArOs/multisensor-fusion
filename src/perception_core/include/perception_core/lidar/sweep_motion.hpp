/// @file sweep_motion.hpp
/// @brief Déformation d'un tour de lidar par le mouvement du porteur, et sa correction.
#pragma once

#include <array>
#include <functional>
#include <optional>

#include "perception_core/common/sensor_data.hpp"
#include "perception_core/common/types.hpp"

namespace perception::lidar {

/// @brief Un lidar tournant mesure chaque azimut à un instant différent. Sans correction, une
/// rotation du porteur de 0,1 rad/s déplace un mur à 60 m de plus d'un demi-mètre d'un bord à
/// l'autre du tour, et le décor fixe paraît bouger.
///
/// Convention : le tour commence à -180° et finit à +180°, à l'instant du message.
class SweepMotion {
 public:
  using PoseAt = std::function<std::optional<Pose>(Time)>;

  /// @param world_T_base_at pose du porteur à un instant ; sans pose, rien n'est modifié
  SweepMotion(const PoseAt& world_T_base_at, Time stamp, double period_s, const Pose& base_T_lidar);

  /// Correction : points mesurés -> repère du lidar à l'instant du message.
  void deskew(std::vector<PointXYZI>& cloud) const;
  /// Simulation : points instantanés -> ce qu'un lidar tournant aurait mesuré.
  Vec3 distort(const Vec3& point) const;

 private:
  static constexpr int kSlices = 36;
  static int slice(double x, double y);

  std::array<Pose, kSlices> measured_T_stamp_;
};

}  // namespace perception::lidar
