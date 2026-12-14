/// @file ego_motion.hpp
/// @brief Pose et vitesse du porteur à un instant quelconque (odométrie + IMU).
#pragma once

#include <optional>

#include "perception_core/sync/imu_integrator.hpp"
#include "perception_core/sync/pose_buffer.hpp"

namespace perception::sync {

/// @brief Estimateur de mouvement propre utilisé pour compenser chaque mesure.
///
/// - instant couvert par l'odométrie : interpolation ;
/// - instant légèrement postérieur : propagation (rotation par l'IMU, translation
///   à vitesse constante), bornée par `max_extrapolation_s`.
class EgoMotion {
 public:
  explicit EgoMotion(double max_extrapolation_s = 0.25);

  /// @param world_T_base pose du porteur dans le repère monde
  /// @param velocity_world vitesse du porteur exprimée dans le repère monde
  void addOdometry(Time t, const Pose& world_T_base, const Vec3& velocity_world);
  void addImu(const ImuSample& sample) { imu_.push(sample); }

  std::optional<Pose> poseAt(Time t) const;
  std::optional<Vec3> velocityAt(Time t) const;
  /// @brief Vitesse angulaire de l'IMU (repère porteur, supposée alignée sur lui).
  std::optional<Vec3> angularVelocityAt(Time t) const;
  /// @brief Vitesse dans le repère monde d'un capteur monté en `base_T_sensor` : vitesse du
  ///        porteur plus ω × bras de levier. Sans IMU à `t`, le second terme est omis.
  std::optional<Vec3> sensorVelocityAt(Time t, const Pose& base_T_sensor) const;

 private:
  bool canExtrapolate(Time from, Time to) const { return to >= from && to - from <= max_extrap_; }

  double max_extrap_;
  PoseBuffer poses_;
  TimedBuffer<Vec3> velocities_;
  ImuIntegrator imu_;
};

}  // namespace perception::sync
