/// @file px4_odometry.hpp
/// @brief Validation et conversion de `px4_msgs/VehicleOdometry` vers ENU / FLU.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

#include "perception_core/common/frames.hpp"

namespace perception::inspection {

// Valeurs des constantes de VehicleOdometry, recopiées pour se passer de px4_msgs.
inline constexpr std::uint8_t kPx4PoseFrameNed = 1;
inline constexpr std::uint8_t kPx4VelocityFrameNed = 1;
inline constexpr std::uint8_t kPx4VelocityFrameBodyFrd = 3;

struct OdometryEnu {
  Vec3 position{Vec3::Zero()};                  ///< m, ENU
  Eigen::Quaterniond world_q_base{1, 0, 0, 0};  ///< FLU -> ENU
  Vec3 velocity_body{Vec3::Zero()};             ///< m/s, FLU
  Vec3 angular_velocity_body{Vec3::Zero()};     ///< rad/s, FLU
};

/// @brief Convertit un message PX4, ou le refuse s'il est inexploitable.
///
/// Sont refusés : un repère de position autre que NED (le repère FRD a un cap
/// arbitraire), un repère de vitesse autre que NED ou BODY_FRD, toute valeur non
/// finie et un quaternion non unitaire.
/// @tparam Msg `px4_msgs::msg::VehicleOdometry` ou une structure de même forme.
template <class Msg>
std::optional<OdometryEnu> px4OdometryToEnu(const Msg& msg) {
  if (msg.pose_frame != kPx4PoseFrameNed) return std::nullopt;
  if (msg.velocity_frame != kPx4VelocityFrameNed &&
      msg.velocity_frame != kPx4VelocityFrameBodyFrd) {
    return std::nullopt;
  }
  const Vec3 p(msg.position[0], msg.position[1], msg.position[2]);
  const Vec3 v(msg.velocity[0], msg.velocity[1], msg.velocity[2]);
  const Vec3 w(msg.angular_velocity[0], msg.angular_velocity[1], msg.angular_velocity[2]);
  const Eigen::Quaterniond q(msg.q[0], msg.q[1], msg.q[2], msg.q[3]);
  if (!p.allFinite() || !v.allFinite() || !w.allFinite() || !q.coeffs().allFinite() ||
      std::abs(q.norm() - 1.0) > 0.05) {
    return std::nullopt;
  }

  const Mat3 r_enu_flu = frames::enuFluFromNedFrd(q.normalized());
  OdometryEnu out;
  out.position = frames::nedToEnu(p);
  out.world_q_base = Eigen::Quaterniond(r_enu_flu);
  out.velocity_body = msg.velocity_frame == kPx4VelocityFrameBodyFrd
                          ? frames::frdToFlu(v)
                          : Vec3(r_enu_flu.transpose() * frames::nedToEnu(v));
  out.angular_velocity_body = frames::frdToFlu(w);
  return out;
}

}  // namespace perception::inspection
