/// @file measurement.hpp
/// @brief Mesures acceptées par le pisteur, une structure par type de capteur.
#pragma once

#include <variant>

#include "perception_core/common/sensor_data.hpp"

namespace perception::tracking {

/// Pose et vitesse du capteur au moment de la mesure (repère monde).
struct SensorState {
  Pose world_T_sensor{Pose::Identity()};
  Vec3 velocity{Vec3::Zero()};
};

/// Position 3D (ex. centroïde lidar), déjà exprimée dans le repère monde.
struct CartesianMeasurement {
  Vec3 position{Vec3::Zero()};
  Mat3 covariance{Mat3::Identity()};
  double moving_fraction{0};  ///< part des points apparus dans de l\'espace libre
};

/// Mesure radar sphérique + vitesse radiale, repère du radar.
struct RadarMeasurement {
  SensorState sensor;
  RadarDetection detection;
  double sigma_range{0.3}, sigma_azimuth{0.01}, sigma_elevation{0.02}, sigma_range_rate{0.1};
  bool use_range_rate{true};
};

/// Direction seule (caméra) : ne permet pas d'initialiser une piste.
struct BearingMeasurement {
  SensorState sensor;
  BearingDetection detection;
  double sigma_azimuth{0.002}, sigma_elevation{0.002};
  double vehicle_score{-1.0};  ///< -1 : le capteur ne classe pas
};

using MeasurementData = std::variant<CartesianMeasurement, RadarMeasurement, BearingMeasurement>;

struct Measurement {
  Time stamp{0};
  int sensor_id{0};  ///< 0..31, utilisé pour `Track::sensor_mask`
  MeasurementData data;
};

}  // namespace perception::tracking
