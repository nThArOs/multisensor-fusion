/// @file pose_buffer.hpp
/// @brief Historique de poses avec interpolation sur SE(3).
#pragma once

#include <optional>

#include "perception_core/sync/timed_buffer.hpp"

namespace perception::sync {

/// @brief Interpolation de pose : slerp sur la rotation, linéaire sur la translation.
Pose interpolatePose(const Pose& a, const Pose& b, double alpha);

/// @brief Historique de poses interrogeable à n'importe quel instant couvert.
class PoseBuffer {
 public:
  explicit PoseBuffer(double max_age_s = 5.0) : buffer_(max_age_s) {}

  void push(Time t, const Pose& pose) { buffer_.push(t, pose); }
  std::optional<Pose> at(Time t) const { return buffer_.interpolate(t, interpolatePose); }
  const TimedBuffer<Pose>::Entry* latest() const { return buffer_.latest(); }

 private:
  TimedBuffer<Pose> buffer_;
};

}  // namespace perception::sync
