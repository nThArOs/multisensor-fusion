/// @file sensor_data.hpp
/// @brief Données brutes et détections produites par chaque capteur.
#pragma once

#include "perception_core/common/types.hpp"

namespace perception {

/// Point lidar (16 octets, compatible `float4` côté CUDA).
struct PointXYZI {
  float x{0}, y{0}, z{0}, intensity{0};
};

/// Échantillon de centrale inertielle, exprimé dans le repère de l'IMU.
struct ImuSample {
  Time stamp{0};
  Vec3 angular_velocity{Vec3::Zero()};     ///< rad/s
  Vec3 linear_acceleration{Vec3::Zero()};  ///< m/s²
};

/// Objet détecté dans un nuage lidar (repère du nuage fourni au détecteur).
struct LidarDetection {
  Vec3 centroid{Vec3::Zero()};
  Vec3 size{Vec3::Zero()};            ///< boîte englobante alignée sur les axes
  Mat3 covariance{Mat3::Identity()};  ///< incertitude sur le centroïde
  int num_points{0};
  /// Part des points apparus dans de l'espace observé libre juste avant.
  double moving_fraction{0};
};

/// Détection radar, repère du radar.
struct RadarDetection {
  double range{0};       ///< m
  double azimuth{0};     ///< rad
  double elevation{0};   ///< rad
  double range_rate{0};  ///< m/s, positif = la cible s'éloigne
  double snr_db{0};
};

/// Détection angulaire d'une caméra (visible ou infrarouge), repère corps de la caméra.
struct BearingDetection {
  double azimuth{0};    ///< rad
  double elevation{0};  ///< rad
  Vec2 pixel{Vec2::Zero()};
  double peak_value{0};
  int area_px{0};
};

}  // namespace perception
