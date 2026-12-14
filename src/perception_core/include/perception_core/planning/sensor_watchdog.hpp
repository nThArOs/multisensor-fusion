/// @file sensor_watchdog.hpp
/// @brief Surveillance de la fraîcheur de l'odométrie et du lidar en vol.
#pragma once

#include <optional>

#include "perception_core/common/types.hpp"

namespace perception::planning {

struct WatchdogParams {
  double odometry_timeout_s{0.5};  ///< s, au-delà l'odométrie est périmée
  double lidar_timeout_s{1.0};     ///< s, au-delà le lidar est périmé
  double land_delay_s{3.0};        ///< s de capteur périmé en continu avant d'atterrir
};

enum class FlightHealth {
  kWaiting,  ///< un capteur n'a encore rien fourni : ne rien commander (pas d'armement)
  kOk,
  kHold,  ///< capteur périmé : vitesse nulle
  kLand,  ///< toujours périmé après le délai : atterrir (définitif)
};

/// @brief Les dates sont celles de réception, sur l'horloge de l'appelant.
class SensorWatchdog {
 public:
  explicit SensorWatchdog(const WatchdogParams& params = {}) : params_(params) {}

  void feedOdometry(Time now) { odometry_ = now; }
  void feedLidar(Time now) { lidar_ = now; }

  FlightHealth check(Time now) {
    if (landing_) return FlightHealth::kLand;
    if (!odometry_ || !lidar_) return FlightHealth::kWaiting;
    if (now - *odometry_ <= params_.odometry_timeout_s &&
        now - *lidar_ <= params_.lidar_timeout_s) {
      stale_since_.reset();
      return FlightHealth::kOk;
    }
    if (!stale_since_) stale_since_ = now;
    landing_ = now - *stale_since_ >= params_.land_delay_s;
    return landing_ ? FlightHealth::kLand : FlightHealth::kHold;
  }

 private:
  WatchdogParams params_;
  std::optional<Time> odometry_, lidar_, stale_since_;
  bool landing_{false};
};

}  // namespace perception::planning
