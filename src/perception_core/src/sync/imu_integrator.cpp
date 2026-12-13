/// @file imu_integrator.cpp
#include "perception_core/sync/imu_integrator.hpp"

#include <vector>

namespace perception::sync {

std::optional<Vec3> ImuIntegrator::angularVelocityAt(Time t) const {
  return buffer_.interpolate(t, lerp<Vec3>);
}

std::optional<Eigen::Quaterniond> ImuIntegrator::deltaRotation(Time ta, Time tb) const {
  if (tb < ta) {
    const auto inverse = deltaRotation(tb, ta);
    if (!inverse) return std::nullopt;
    return inverse->conjugate();
  }
  const auto& entries = buffer_.entries();
  if (entries.size() < 2 || ta < entries.front().first || tb > entries.back().first) {
    return std::nullopt;
  }

  // Sous-intervalles délimités par ta, chaque échantillon IMU de ]ta, tb[, puis tb.
  std::vector<Time> cuts{ta};
  for (const auto& [t, w] : entries) {
    if (t > ta && t < tb) cuts.push_back(t);
  }
  cuts.push_back(tb);

  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
    const double h = cuts[i + 1] - cuts[i];
    const auto w = angularVelocityAt(0.5 * (cuts[i] + cuts[i + 1]));
    if (!w) return std::nullopt;
    const Vec3 dtheta = *w * h;
    const double angle = dtheta.norm();
    if (angle > 1e-12) q *= Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle));
  }
  return q.normalized();
}

}  // namespace perception::sync
