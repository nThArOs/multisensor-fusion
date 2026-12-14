/// @file radar_model.hpp
/// @brief Modèle physique simplifié d'un radar : géométrie, bilan de liaison, détection.
#pragma once

#include "perception_core/common/geometry.hpp"
#include "perception_core/common/sensor_data.hpp"

namespace perception::radar {

struct RadarParams {
  double max_range{200.0};         ///< m
  double fov_azimuth{1.0472};      ///< rad, ouverture totale (60°)
  double fov_elevation{0.349};     ///< rad, ouverture totale (20°)
  double sigma_range{0.3};         ///< m
  double sigma_azimuth{0.0087};    ///< rad (0,5°)
  double sigma_elevation{0.0175};  ///< rad (1°)
  double sigma_range_rate{0.1};    ///< m/s
  double snr_ref_db{30.0};         ///< SNR d'une cible de 1 m² à `ref_range`
  double ref_range{50.0};          ///< m
  double min_snr_db{10.0};         ///< seuil de détection (Pd = 0,5)
  double clutter_per_scan{2.0};    ///< nombre moyen de fausses alarmes par scan
  double occlusion_loss_db{0.0};   ///< perte de SNR derrière un autre objet (0 : ignoré)
};

/// @brief SNR selon l'équation radar : décroissance en 1/R⁴, proportionnel à la SER.
double snrDb(const RadarParams& params, double range, double rcs_m2);

/// @brief Probabilité de détection (sigmoïde : 0,5 au seuil, ~0,95 à +6 dB).
double detectionProbability(const RadarParams& params, double snr_db);

/// @brief Vrai si la direction est dans le champ de vue et la portée du radar.
bool inFieldOfView(const RadarParams& params, const RadarDetection& detection);

/// @brief Mesure idéale (sans bruit) d'une cible.
/// @param world_T_radar pose du radar ; les vitesses sont exprimées dans le repère monde.
RadarDetection idealMeasurement(const Pose& world_T_radar, const Vec3& radar_velocity,
                                const Vec3& target_position, const Vec3& target_velocity);

/// @brief Point 3D (repère radar) correspondant à une détection.
inline Vec3 toCartesian(const RadarDetection& d) {
  return sphericalToCartesian(d.range, d.azimuth, d.elevation);
}

}  // namespace perception::radar
