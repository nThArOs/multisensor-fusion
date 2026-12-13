/// @file types.hpp
/// @brief Alias mathématiques et unité de temps communs à tous les modules.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace perception {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

/// Transformation rigide (rotation + translation). Convention de nommage :
/// `a_T_b` exprime dans le repère `a` un point donné dans le repère `b`.
using Pose = Eigen::Isometry3d;

/// Temps en secondes, horodatage capteur (même horloge pour tous les capteurs).
using Time = double;

}  // namespace perception
