/// @file sensor_monitor.hpp
/// @brief Santé d'un flux capteur, jugée sur l'horloge de l'appelant.
#pragma once

#include "perception_core/common/types.hpp"

namespace perception::sync {

enum class SensorHealth {
  Ok,      ///< exploité récemment
  Stale,   ///< a fonctionné, plus rien d'exploitable depuis le délai
  Absent,  ///< jamais rien d'exploitable
};

/// @brief Retient la dernière fois qu'une donnée du capteur a réellement servi. Un message reçu
///        mais inexploitable (extrinsèque manquante, trop tard) ne compte pas.
class SensorMonitor {
 public:
  void markUsed(Time now) {
    last_used_ = now;
    used_ = true;
  }
  void reset() { used_ = false; }

  SensorHealth health(Time now, double timeout_s) const {
    if (!used_) return SensorHealth::Absent;
    return now - last_used_ > timeout_s ? SensorHealth::Stale : SensorHealth::Ok;
  }
  /// s depuis la dernière utilisation, -1 si jamais utilisé.
  double age(Time now) const { return used_ ? now - last_used_ : -1.0; }

 private:
  Time last_used_{0};
  bool used_{false};
};

}  // namespace perception::sync
