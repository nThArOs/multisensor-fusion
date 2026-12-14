/// @file local_planner.cpp
#include "perception_core/planning/local_planner.hpp"

#include <algorithm>
#include <cmath>

#include "perception_core/common/geometry.hpp"

namespace perception::planning {

double LocalPlanner::freeLength(const Vec3& start, const Vec3& dir, double max_length,
                                const mapping::VoxelMap& map) const {
  const double step = 0.5 * map.params().resolution;
  bool escaping = map.isInflated(start);
  // En sortie de zone gonflée, on n'accepte que des directions qui s'éloignent des
  // obstacles : la distance à l'obstacle le plus proche ne doit jamais diminuer.
  double last_clearance = escaping ? map.clearance(start) : 0.0;
  double length = 0.0;
  const int steps = static_cast<int>(std::ceil(max_length / step));
  for (int i = 1; i <= steps; ++i) {
    const double s = std::min(i * step, max_length);  // dernier pas : exactement max_length
    const Vec3 p = start + dir * s;
    if (map.isOccupied(p)) break;  // jamais à travers un obstacle
    const bool inflated = map.isInflated(p);
    if (escaping) {
      if (!inflated) {
        escaping = false;  // sorti de la zone de sécurité
      } else {
        const double c = map.clearance(p);
        if (c < last_clearance - 1e-6) break;  // on se rapproche d'un obstacle
        last_clearance = c;
      }
    } else if (inflated) {
      break;
    }
    length = s;
  }
  // Une direction qui reste dans la zone gonflée n'est pas une échappatoire.
  return escaping ? 0.0 : length;
}

VelocityCommand LocalPlanner::plan(const Vec3& position, const Vec3& current_velocity,
                                   const Vec3& goal, const mapping::VoxelMap& map) const {
  VelocityCommand cmd;
  const Vec3 to_goal = goal - position;
  const double distance = to_goal.norm();
  if (distance < params_.goal_tolerance) return cmd;

  const Vec3 goal_dir = to_goal / distance;
  const double goal_yaw = std::atan2(goal_dir.y(), goal_dir.x());
  const double goal_pitch = std::asin(std::clamp(goal_dir.z(), -1.0, 1.0));
  const double speed_now = current_velocity.norm();
  const Vec3 current_dir = speed_now > 0.1 ? Vec3(current_velocity / speed_now) : goal_dir;
  const double reach = std::min(params_.horizon, distance);

  double best_score = -1e9;
  for (int ip = -params_.pitch_samples; ip <= params_.pitch_samples; ++ip) {
    const double pitch =
        std::clamp(goal_pitch + ip * params_.pitch_step_deg * kPi / 180.0, -1.2, 1.2);
    for (int iy = 0; iy < params_.yaw_samples; ++iy) {
      // iy = 0 correspond exactement à la direction du but (en azimut).
      const double yaw = goal_yaw + 2.0 * kPi * iy / params_.yaw_samples;
      const Vec3 dir(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
                     std::sin(pitch));
      const double free = freeLength(position, dir, reach, map);
      if (free < std::min(params_.min_free_length, reach)) continue;

      // Progression : de combien le point atteignable rapproche du but.
      const double progress = (distance - (position + dir * free - goal).norm()) / reach;
      const double score = params_.weight_goal * progress + params_.weight_free * free / reach +
                           params_.weight_smooth * dir.dot(current_dir);
      if (score > best_score) {
        best_score = score;
        cmd.free_length = free;
        cmd.velocity = dir;
      }
    }
  }

  if (best_score <= -1e9) {
    cmd.blocked = true;
    cmd.velocity.setZero();
    return cmd;
  }
  // Vitesse limitée par la distance au but et par la distance libre (freinage).
  const double speed =
      std::min({params_.max_speed, distance, params_.braking_gain * cmd.free_length + 0.2});
  cmd.velocity *= speed;
  return cmd;
}

}  // namespace perception::planning
