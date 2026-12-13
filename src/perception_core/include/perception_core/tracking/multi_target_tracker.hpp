/// @file multi_target_tracker.hpp
/// @brief Pisteur multi-cibles multi-capteurs (GNN + filtre de Kalman étendu).
#pragma once

#include <memory>
#include <vector>

#include "perception_core/tracking/measurement.hpp"
#include "perception_core/tracking/motion_model.hpp"
#include "perception_core/tracking/track.hpp"
#include "perception_core/tracking/track_lifecycle.hpp"

namespace perception::tracking {

struct TrackerParams {
  double accel_sigma_xy{1.0};        ///< m/s², modèle de mouvement par défaut
  double accel_sigma_z{0.2};         ///< m/s²
  double init_velocity_sigma{10.0};  ///< m/s, vitesse inconnue à l'initialisation
  double gate_probability{0.999};    ///< fenêtre de validation (χ²)
  LifecycleParams lifecycle;
};

/// @brief Traite des scans asynchrones dans l'ordre chronologique.
///
/// Pour chaque scan : prédiction de toutes les pistes à l'instant du scan,
/// fenêtre de validation de Mahalanobis, affectation globale (hongrois) sur la
/// log-vraisemblance, mise à jour de Kalman (forme de Joseph), création de pistes
/// à partir des mesures libres, puis élagage.
class MultiTargetTracker {
 public:
  explicit MultiTargetTracker(const TrackerParams& params = {},
                              std::shared_ptr<const MotionModel> motion_model = nullptr);

  /// @brief Traite un scan (mesures d'un même capteur au même instant).
  void processScan(Time stamp, const std::vector<Measurement>& scan);

  /// @brief Pistes prédites à `t`, sans modifier l'état interne.
  std::vector<Track> tracksAt(Time t, bool confirmed_only = true) const;

  const std::vector<Track>& tracks() const { return tracks_; }
  Time lastStamp() const { return last_stamp_; }

 private:
  void predictTo(Track& track, Time t) const;
  void initiate(const Measurement& m, Time stamp);

  TrackerParams params_;
  std::shared_ptr<const MotionModel> motion_;
  TrackLifecycle lifecycle_;
  std::vector<Track> tracks_;
  int next_id_{1};
  Time last_stamp_{0};
};

}  // namespace perception::tracking
