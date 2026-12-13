/// @file pinhole_camera.hpp
/// @brief Modèle de caméra sténopé (sans distorsion).
#pragma once

#include <optional>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::calib {

/// @brief Rotation repère corps (x devant, y gauche, z haut)
///        -> repère optique (z devant, x droite, y bas).
Mat3 bodyToOpticalRotation();

/// @brief Caméra sténopé. Les points 3D sont exprimés dans le repère CORPS de la caméra.
struct PinholeCamera {
  double fx{1}, fy{1}, cx{0}, cy{0};
  int width{0}, height{0};

  /// @brief Construit une caméra à pixels carrés depuis son champ horizontal.
  static PinholeCamera fromHorizontalFov(int width, int height, double hfov_rad);

  /// @brief Projette un point ; nullopt s'il est derrière la caméra ou hors image.
  std::optional<Vec2> project(const Vec3& point_body) const;

  /// @brief Direction unitaire (repère corps) du rayon passant par un pixel.
  Vec3 bearing(const Vec2& pixel) const;
};

/// @brief Erreur de reprojection moyenne (px) de points 3D vers leurs pixels observés.
/// @param cam_T_points pose du repère des points dans le repère caméra
double meanReprojectionError(const PinholeCamera& camera, const Pose& cam_T_points,
                             const std::vector<Vec3>& points, const std::vector<Vec2>& pixels);

}  // namespace perception::calib
