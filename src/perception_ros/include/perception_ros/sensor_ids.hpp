/// @file sensor_ids.hpp
/// @brief Identifiants des capteurs (bits de `Track.sensor_mask`).
#pragma once

namespace perception_ros {

enum SensorId : int { kLidar = 0, kRadar = 1, kThermal = 2, kCamera = 3 };

}  // namespace perception_ros
