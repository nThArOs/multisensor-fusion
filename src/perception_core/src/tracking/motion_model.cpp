/// @file motion_model.cpp
#include "perception_core/tracking/motion_model.hpp"

namespace perception::tracking {

ConstantVelocityModel::ConstantVelocityModel(double accel_sigma_xy, double accel_sigma_z)
    : accel_variance_(accel_sigma_xy * accel_sigma_xy, accel_sigma_xy * accel_sigma_xy,
                      accel_sigma_z * accel_sigma_z) {}

void ConstantVelocityModel::predict(StateVec& x, StateCov& P, double dt) const {
  if (dt <= 0) return;
  StateCov F = StateCov::Identity();
  F.topRightCorner<3, 3>() = Mat3::Identity() * dt;

  // Bruit de processus discrétisé, axe par axe (position / vitesse corrélées).
  StateCov Q = StateCov::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    const double q = accel_variance_(axis);
    Q(axis, axis) = q * dt * dt * dt / 3.0;
    Q(axis, axis + 3) = Q(axis + 3, axis) = q * dt * dt / 2.0;
    Q(axis + 3, axis + 3) = q * dt;
  }
  x = F * x;
  P = F * P * F.transpose() + Q;
}

}  // namespace perception::tracking
