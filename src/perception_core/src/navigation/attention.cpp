/// @file attention.cpp
#include "perception_core/navigation/attention.hpp"

#include <algorithm>
#include <cmath>

namespace perception::nav {
namespace {

constexpr double kSameObject = 3.0;  // m
constexpr double kMemory = 20.0;     // s avant de revérifier un objet
constexpr double kMaxRange = 40.0;   // m, au-delà la caméra ne reconnaît plus rien

double planarDistance(const Vec3& a, const Vec3& b) { return (a - b).head<2>().norm(); }

}  // namespace

double priority(const Candidate& c, const Vec3& ego_position, double ego_heading) {
  const Vec3 d = c.position - ego_position;
  const double range = d.head<2>().norm();
  if (range > kMaxRange) return 0.0;
  const double facing = std::max(0.0, std::cos(std::atan2(d.y(), d.x()) - ego_heading));
  const double heading_weight = 0.1 + 0.9 * facing * facing;
  return heading_weight / (1.0 + range / 15.0) * (c.moving ? 2.0 : 1.0);
}

double fuseBelief(double prior, double evidence) { return 1.0 - (1.0 - prior) * (1.0 - evidence); }

std::optional<Candidate> AttentionSelector::select(const std::vector<Candidate>& candidates,
                                                   const Vec3& ego_position, double ego_heading,
                                                   Time now) {
  verdicts_.erase(std::remove_if(verdicts_.begin(), verdicts_.end(),
                                 [&](const Verdict& v) { return now - v.stamp > kMemory; }),
                  verdicts_.end());
  if (current_) {
    // Suit la cible si elle a bougé ; l'abandonne si plus aucun capteur ne la voit.
    for (const auto& c : candidates) {
      if (planarDistance(c.position, current_->position) < kSameObject) {
        current_ = c;
        return current_;
      }
    }
    current_.reset();
  }
  double best = 0.0;
  for (const auto& c : candidates) {
    const bool known = std::any_of(verdicts_.begin(), verdicts_.end(), [&](const Verdict& v) {
      return planarDistance(v.position, c.position) < kSameObject;
    });
    const double p = known ? 0.0 : priority(c, ego_position, ego_heading);
    if (p > best) {
      best = p;
      current_ = c;
    }
  }
  return current_;
}

void AttentionSelector::report(const std::string& label, double camera_confidence, Time now) {
  if (!current_) return;
  // Le lidar seul laisse un doute : un gabarit de véhicule est un indice, pas une preuve.
  const bool car_sized = current_->extent > 1.5 && current_->extent < 7.0;
  double belief = fuseBelief(car_sized ? 0.35 : 0.1, camera_confidence);
  if (current_->moving) belief = fuseBelief(belief, 0.3);
  verdicts_.push_back({current_->position, label, belief, now});
  current_.reset();
}

}  // namespace perception::nav
