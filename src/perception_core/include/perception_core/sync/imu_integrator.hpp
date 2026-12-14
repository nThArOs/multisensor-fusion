/// @file imu_integrator.hpp
/// @brief Intégration des gyromètres entre deux instants.
#pragma once

#include <optional>

#include "perception_core/common/sensor_data.hpp"
#include "perception_core/sync/timed_buffer.hpp"

namespace perception::sync {

/// @brief Calcule la rotation relative du porteur entre deux instants à partir des gyros.
///
/// La vitesse angulaire est interpolée linéairement et intégrée par sous-pas
/// (point milieu entre deux échantillons IMU consécutifs).
class ImuIntegrator {
 public:
  explicit ImuIntegrator(double max_age_s = 5.0) : buffer_(max_age_s) {}

  void push(const ImuSample& sample) { buffer_.push(sample.stamp, sample.angular_velocity); }
  bool empty() const { return buffer_.empty(); }
  const TimedBuffer<Vec3>::Entry* latest() const { return buffer_.latest(); }

  /// @brief Vitesse angulaire interpolée à `t`.
  std::optional<Vec3> angularVelocityAt(Time t) const;

  /// @brief Rotation `q` telle que R(tb) = R(ta) · q. Fonctionne aussi si tb < ta.
  std::optional<Eigen::Quaterniond> deltaRotation(Time ta, Time tb) const;

 private:
  TimedBuffer<Vec3> buffer_;
};

}  // namespace perception::sync
