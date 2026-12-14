/// @file sweep_motion.cpp
#include "perception_core/lidar/sweep_motion.hpp"

#include <algorithm>
#include <cmath>

namespace perception::lidar {

SweepMotion::SweepMotion(const PoseAt& world_T_base_at, Time stamp, double period_s,
                         const Pose& base_T_lidar) {
  measured_T_stamp_.fill(Pose::Identity());
  const auto end = world_T_base_at(stamp);
  if (!end) return;
  for (int i = 0; i < kSlices; ++i) {
    const auto then = world_T_base_at(stamp - period_s * (1.0 - (i + 0.5) / kSlices));
    if (then) measured_T_stamp_[i] = (*then * base_T_lidar).inverse() * (*end * base_T_lidar);
  }
}

int SweepMotion::slice(double x, double y) {
  const double turn = (std::atan2(y, x) + M_PI) / (2.0 * M_PI);
  return std::clamp(static_cast<int>(turn * kSlices), 0, kSlices - 1);
}

Vec3 SweepMotion::distort(const Vec3& point) const {
  return measured_T_stamp_[slice(point.x(), point.y())] * point;
}

void SweepMotion::deskew(std::vector<PointXYZI>& cloud) const {
  std::array<Pose, kSlices> stamp_T_measured;
  for (int i = 0; i < kSlices; ++i) stamp_T_measured[i] = measured_T_stamp_[i].inverse();
  for (auto& p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
    const Vec3 q = stamp_T_measured[slice(p.x, p.y)] * Vec3(p.x, p.y, p.z);
    p.x = static_cast<float>(q.x());
    p.y = static_cast<float>(q.y());
    p.z = static_cast<float>(q.z());
  }
}

}  // namespace perception::lidar
