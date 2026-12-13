/// @file geometry.hpp
/// @brief Conventions angulaires et conversions cartésien <-> sphérique.
///
/// Repères « corps » des capteurs (REP-103) : x devant, y à gauche, z en haut.
/// Azimut = atan2(y, x) ; élévation = atan2(z, hypot(x, y)).
#pragma once

#include <cmath>

#include "perception_core/common/types.hpp"

namespace perception {

inline constexpr double kPi = 3.14159265358979323846;

/// @brief Ramène un angle dans ]-π, π].
inline double wrapAngle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a <= 0.0) a += 2.0 * kPi;
  return a - kPi;
}

/// @brief Point cartésien -> (distance, azimut, élévation).
inline Vec3 cartesianToSpherical(const Vec3& p) {
  return {p.norm(), std::atan2(p.y(), p.x()), std::atan2(p.z(), std::hypot(p.x(), p.y()))};
}

/// @brief (distance, azimut, élévation) -> point cartésien.
inline Vec3 sphericalToCartesian(double range, double azimuth, double elevation) {
  const double ce = std::cos(elevation);
  return {range * ce * std::cos(azimuth), range * ce * std::sin(azimuth),
          range * std::sin(elevation)};
}

/// @brief Angle (rad) entre deux rotations.
inline double rotationAngle(const Mat3& a, const Mat3& b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle();
}

/// @brief Pose à partir de roulis, tangage, lacet (convention ZYX) et d'une translation.
inline Pose poseFromRpy(double roll, double pitch, double yaw, const Vec3& t) {
  Pose p = Pose::Identity();
  p.linear() = (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) * Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
                Eigen::AngleAxisd(roll, Vec3::UnitX()))
                   .toRotationMatrix();
  p.translation() = t;
  return p;
}

}  // namespace perception
