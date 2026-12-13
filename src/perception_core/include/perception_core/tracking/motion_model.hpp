/// @file motion_model.hpp
/// @brief Modèles d'évolution de l'état (pattern Strategy : remplaçable par un IMM, CT…).
#pragma once

#include "perception_core/tracking/track.hpp"

namespace perception::tracking {

class MotionModel {
 public:
  virtual ~MotionModel() = default;
  /// @brief Propage l'état et sa covariance de `dt` secondes.
  virtual void predict(StateVec& x, StateCov& P, double dt) const = 0;
};

/// @brief Vitesse constante, bruit d'accélération blanc (modèle « white noise jerk » discret).
class ConstantVelocityModel final : public MotionModel {
 public:
  /// @param accel_sigma_xy écart-type de l'accélération horizontale (m/s²)
  /// @param accel_sigma_z  écart-type de l'accélération verticale (m/s²)
  ConstantVelocityModel(double accel_sigma_xy, double accel_sigma_z);
  void predict(StateVec& x, StateCov& P, double dt) const override;

 private:
  Vec3 accel_variance_;
};

}  // namespace perception::tracking
