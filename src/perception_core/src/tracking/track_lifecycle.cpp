/// @file track_lifecycle.cpp
#include "perception_core/tracking/track_lifecycle.hpp"

#include <cmath>

namespace perception::tracking {

void TrackLifecycle::onUpdate(Track& track) const {
  ++track.hits;
  if (!track.confirmed() && track.hits >= params_.confirm_hits) {
    track.status = TrackStatus::Confirmed;
  }
}

bool TrackLifecycle::shouldDelete(const Track& track, Time now) const {
  if (!track.confirmed() && now - track.created > params_.tentative_timeout_s) return true;
  if (now - track.last_update > params_.max_coast_s) return true;
  const double position_sigma = std::sqrt(track.P.topLeftCorner<3, 3>().trace());
  return position_sigma > params_.max_position_sigma;
}

}  // namespace perception::tracking
