/// @file obstacle_avoider.cpp
#include "perception_core/navigation/obstacle_avoider.hpp"

#include <algorithm>
#include <cmath>

namespace perception::nav {
namespace {

constexpr double kMaxHeading = 2.1;      // rad (≈ 120°)
constexpr double kHeadingStep = 0.0873;  // rad (≈ 5°)
constexpr double kMoverRadius = 2.0;     // m, demi-longueur d'un véhicule

}  // namespace

double ObstacleAvoider::clearance(const std::vector<Vec3>& points,
                                  const std::vector<MovingObstacle>& movers, double heading) const {
  const double c = std::cos(heading), s = std::sin(heading);
  double free = params_.lookahead;
  const auto check = [&](double x, double y, double extra) {
    const double along = c * x + s * y;
    const double across = std::abs(-s * x + c * y);
    // Un point déjà dans la marge n'interdit que les caps qui s'en rapprochent : sinon, le long
    // d'un mur, tous les caps seraient bloqués, y compris celui qui le longe.
    const double half_width =
        std::min(params_.robot_radius + params_.margin + extra, 0.9 * std::hypot(x, y));
    if (along > 0.0 && across < half_width) {
      free = std::min(free, std::max(0.0, along - params_.robot_radius - extra));
    }
  };
  for (const auto& p : points) check(p.x(), p.y(), 0.0);
  // Un mobile occupe tout le trajet qu'il va parcourir pendant l'horizon.
  for (const auto& m : movers) {
    for (double t = 0.0; t <= params_.horizon_s; t += 0.5) {
      const Vec3 p = m.position + m.velocity * t;
      check(p.x(), p.y(), kMoverRadius);
    }
  }
  return free;
}

Command ObstacleAvoider::update(const std::vector<Vec3>& points,
                                const std::vector<MovingObstacle>& movers, double goal_heading) {
  Command best;
  double best_score = -1e9;
  for (double h = -kMaxHeading; h <= kMaxHeading; h += kHeadingStep) {
    const double free = clearance(points, movers, h);
    const double score = free / params_.lookahead - 0.5 * std::abs(h - goal_heading) / M_PI -
                         0.15 * std::abs(h - previous_heading_) / M_PI;
    if (score > best_score) {
      best_score = score;
      best.heading = h;
      best.clearance = free;
    }
  }
  previous_heading_ = best.heading;
  const double openness = std::clamp(
      (best.clearance - params_.stop_distance) / (params_.lookahead - params_.stop_distance), 0.0,
      1.0);
  best.speed = best.clearance > params_.stop_distance
                   ? params_.cruise_speed * std::max(0.25, openness)
                   : 0.0;
  best.yaw_rate = std::clamp(1.2 * best.heading, -params_.max_yaw_rate, params_.max_yaw_rate);
  return best;
}

}  // namespace perception::nav
