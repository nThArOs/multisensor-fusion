/// @file pose_buffer.cpp
#include "perception_core/sync/pose_buffer.hpp"

namespace perception::sync {

Pose interpolatePose(const Pose& a, const Pose& b, double alpha) {
  const Eigen::Quaterniond qa(a.rotation());
  const Eigen::Quaterniond qb(b.rotation());
  Pose out = Pose::Identity();
  out.linear() = qa.slerp(alpha, qb).toRotationMatrix();
  out.translation() = lerp<Vec3>(a.translation(), b.translation(), alpha);
  return out;
}

}  // namespace perception::sync
