/// @file ego_motion.cpp
#include "perception_core/sync/ego_motion.hpp"

namespace perception::sync {

EgoMotion::EgoMotion(double max_extrapolation_s) : max_extrap_(max_extrapolation_s) {}

void EgoMotion::addOdometry(Time t, const Pose& world_T_base, const Vec3& velocity_world) {
  poses_.push(t, world_T_base);
  velocities_.push(t, velocity_world);
}

std::optional<Pose> EgoMotion::poseAt(Time t) const {
  if (auto pose = poses_.at(t)) return pose;

  const auto* last = poses_.latest();
  if (!last || !canExtrapolate(last->first, t)) return std::nullopt;

  Pose out = last->second;
  if (const auto dq = imu_.deltaRotation(last->first, t)) {
    out.linear() = out.linear() * dq->toRotationMatrix();
  }
  if (const auto* v = velocities_.latest()) out.translation() += v->second * (t - last->first);
  return out;
}

std::optional<Vec3> EgoMotion::velocityAt(Time t) const {
  if (auto v = velocities_.interpolate(t, lerp<Vec3>)) return v;
  const auto* last = velocities_.latest();
  if (last && canExtrapolate(last->first, t)) return last->second;
  return std::nullopt;
}

}  // namespace perception::sync
