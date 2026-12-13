/// @file frames.hpp
/// @brief Conversions entre les conventions de repères PX4 (NED / FRD) et ROS (ENU / FLU).
///
/// PX4 : monde North-East-Down, corps Forward-Right-Down.
/// ROS (REP-103) : monde East-North-Up, corps Forward-Left-Up.
#pragma once

#include "perception_core/common/geometry.hpp"

namespace perception::frames {

/// Rotation ENU <- NED (symétrique : c'est aussi NED <- ENU).
inline Mat3 enuFromNed() {
  Mat3 r;
  r << 0, 1, 0,  //
      1, 0, 0,   //
      0, 0, -1;
  return r;
}

/// Rotation FLU <- FRD (symétrique).
inline Mat3 fluFromFrd() { return Eigen::Vector3d(1, -1, -1).asDiagonal(); }

inline Vec3 nedToEnu(const Vec3& v) { return enuFromNed() * v; }
inline Vec3 enuToNed(const Vec3& v) { return enuFromNed() * v; }
inline Vec3 frdToFlu(const Vec3& v) { return fluFromFrd() * v; }

/// @brief Attitude PX4 (q tel que v_ned = q * v_frd) -> attitude ROS (v_enu = R * v_flu).
inline Mat3 enuFluFromNedFrd(const Eigen::Quaterniond& q_ned_frd) {
  return enuFromNed() * q_ned_frd.toRotationMatrix() * fluFromFrd();
}

/// @brief Lacet ENU (0 = Est, sens trigonométrique) <-> cap NED (0 = Nord, sens horaire).
inline double yawEnuToNed(double yaw_enu) { return wrapAngle(kPi / 2 - yaw_enu); }
inline double yawNedToEnu(double yaw_ned) { return wrapAngle(kPi / 2 - yaw_ned); }

}  // namespace perception::frames
