/// @file track_lifecycle.hpp
/// @brief Règles de confirmation et de suppression des pistes.
#pragma once

#include "perception_core/tracking/track.hpp"

namespace perception::tracking {

struct LifecycleParams {
  int confirm_hits{3};              ///< mises à jour nécessaires pour confirmer
  double tentative_timeout_s{1.5};  ///< une piste non confirmée à temps est supprimée
  double max_coast_s{3.0};          ///< durée max sans mise à jour
  double max_position_sigma{30.0};  ///< m, au-delà la piste n'est plus exploitable
};

/// @brief Politique de gestion des pistes, séparée du filtrage pour rester ajustable.
class TrackLifecycle {
 public:
  explicit TrackLifecycle(const LifecycleParams& params = {}) : params_(params) {}

  /// @brief À appeler après chaque mise à jour réussie.
  void onUpdate(Track& track) const;

  bool shouldDelete(const Track& track, Time now) const;

 private:
  LifecycleParams params_;
};

}  // namespace perception::tracking
