/// @file multi_target_tracker.hpp
/// @brief Pisteur multi-cibles multi-capteurs (GNN + filtre de Kalman étendu).
#pragma once

#include <cstddef>
#include <functional>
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
  /// Détections radar "en mouvement" requises pour publier une piste (0 : pas de filtre).
  /// Écarte le décor fixe, dont la vitesse radiale est nulle une fois le porteur compensé.
  int min_moving_hits{0};
  double min_existence{0.0};     ///< probabilité d'existence requise pour publier
  double min_radial_speed{0.5};  ///< m/s, seuil de vitesse radiale compensée
  /// Part de points lidar apparus en espace libre au-delà de laquelle l\'objet bouge.
  double min_moving_fraction{0.7};
  /// Une piste lente (< min_radial_speed) sans preuve de mouvement depuis ce délai n'est plus
  /// publiée (0 : la preuve n'expire jamais). Contrepartie : une cible qui s'arrête disparaît.
  double motion_timeout_s{0.0};
  /// Délai minimal entre deux avis de la caméra comptés sur une piste, dans un sens comme dans
  /// l'autre (0 : chaque image compte). Des images successives sont corrélées.
  double class_period_s{0.0};
  /// Plafonds qui bornent le coût (la mémoire et le temps de calcul restent finis face à un
  /// capteur saturé). Délestage : au-delà de `max_measurements`, seules les premières mesures du
  /// scan sont traitées (à l'appelant de mettre les plus importantes en tête) ; au-delà de
  /// `max_tracks`, on garde les pistes confirmées d'abord, puis les plus probables, puis les plus
  /// récemment mises à jour. Les défauts laissent de la marge au-dessus des pics des rejeux de
  /// référence (environ 400 pistes et 200 mesures par scan) : ils ne délestent qu'en cas anormal.
  std::size_t max_tracks{1024};
  std::size_t max_measurements{512};
  LifecycleParams lifecycle;
};

/// Ce qu'un scan pouvait voir : ne pas détecter un objet visible est aussi une information.
struct Coverage {
  std::function<bool(const Vec3&)> sees;  ///< position monde dans le champ du capteur
  double detection_probability{0.5};
  double likelihood_ratio{4.0};  ///< P(détection | objet) / P(détection | fausse alarme)
  bool classifies{false};        ///< le capteur distingue les véhicules
  /// Le capteur ne signale que des véhicules (réseau) ou des objets chauds : son silence ne
  /// compte contre l'existence qu'à hauteur de la probabilité que la piste soit un véhicule.
  bool vehicles_only{false};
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

  /// @brief Traite un scan (mesures d'un même capteur au même instant). Un scan antérieur de
  ///        plus d'une seconde au dernier traité signale un recul d'horloge : les pistes sont
  ///        abandonnées.
  void processScan(Time stamp, const std::vector<Measurement>& scan,
                   const Coverage* coverage = nullptr);

  /// @brief Supprime les pistes périmées à `now`, même si aucun scan n'arrive plus.
  void prune(Time now);

  /// @brief Oublie toutes les pistes (recul d'horloge). Les identifiants ne sont pas réutilisés.
  void reset();

  /// @brief Pistes prédites à `t`, sans modifier l'état interne.
  std::vector<Track> tracksAt(Time t, bool confirmed_only = true) const;

  const std::vector<Track>& tracks() const { return tracks_; }
  Time lastStamp() const { return last_stamp_; }
  const TrackerParams& params() const { return params_; }
  std::size_t shedMeasurements() const { return shed_measurements_; }
  std::size_t shedTracks() const { return shed_tracks_; }

 private:
  void predictTo(Track& track, Time t) const;
  void initiate(const Measurement& m, Time stamp);

  TrackerParams params_;
  std::shared_ptr<const MotionModel> motion_;
  TrackLifecycle lifecycle_;
  std::vector<Track> tracks_;
  int next_id_{1};
  Time last_stamp_{0};
  std::size_t shed_measurements_{0};
  std::size_t shed_tracks_{0};
};

}  // namespace perception::tracking
