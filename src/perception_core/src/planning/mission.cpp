/// @file mission.cpp
#include "perception_core/planning/mission.hpp"

#include <cmath>

#include "perception_core/common/geometry.hpp"

namespace perception::planning {

std::vector<Waypoint> makeOrbitInspection(const Vec3& home, const Vec3& structure_center,
                                          double radius, const std::vector<double>& altitudes,
                                          int points_per_orbit, double hold_s) {
  std::vector<Waypoint> mission;
  if (altitudes.empty()) return mission;
  const double first_alt = altitudes.front();
  mission.push_back({Vec3(home.x(), home.y(), first_alt), 0.0, 0.0});  // décollage

  // L'orbite commence du côté du point de départ.
  const Vec3 from_center = home - structure_center;
  const double start_angle = std::atan2(from_center.y(), from_center.x());
  for (const double alt : altitudes) {
    for (int k = 0; k <= points_per_orbit; ++k) {  // tour complet, retour au point initial
      const double a = start_angle + 2.0 * kPi * k / points_per_orbit;
      const Vec3 p(structure_center.x() + radius * std::cos(a),
                   structure_center.y() + radius * std::sin(a), alt);
      // Cap vers le centre de la structure.
      mission.push_back({p, wrapAngle(a + kPi), hold_s});
    }
  }
  mission.push_back({Vec3(home.x(), home.y(), altitudes.back()), 0.0, 0.0});  // retour
  return mission;
}

MissionManager::MissionManager(std::vector<Waypoint> waypoints, double acceptance_radius,
                               double waypoint_timeout_s, int max_consecutive_timeouts)
    : waypoints_(std::move(waypoints)),
      acceptance_(acceptance_radius),
      timeout_s_(waypoint_timeout_s),
      max_consecutive_timeouts_(max_consecutive_timeouts) {}

const Waypoint* MissionManager::current() const {
  return finished() ? nullptr : &waypoints_[index_];
}

const Waypoint* MissionManager::update(const Vec3& position, Time now) {
  if (finished()) return nullptr;
  const Waypoint& wp = waypoints_[index_];
  if (!waypoint_start_) waypoint_start_ = now;
  if ((position - wp.position).norm() > acceptance_) {
    holding_ = false;
    if (now - *waypoint_start_ < timeout_s_) return &wp;
    ++skipped_;
    aborted_ = ++consecutive_timeouts_ >= max_consecutive_timeouts_;
    ++index_;
    waypoint_start_ = now;
    return current();
  }
  if (!holding_) {
    holding_ = true;
    hold_start_ = now;
  }
  if (now - hold_start_ >= wp.hold_s) {
    ++index_;
    holding_ = false;
    consecutive_timeouts_ = 0;
    waypoint_start_ = now;
  }
  return current();
}

}  // namespace perception::planning
