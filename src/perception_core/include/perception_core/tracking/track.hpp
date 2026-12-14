/// @file track.hpp
/// @brief État d'une piste (modèle cinématique 3D) et métadonnées de cycle de vie.
#pragma once

#include <cstdint>

#include "perception_core/common/types.hpp"

namespace perception::tracking {

/// État [px py pz vx vy vz] dans le repère monde.
using StateVec = Eigen::Matrix<double, 6, 1>;
using StateCov = Eigen::Matrix<double, 6, 6>;

enum class TrackStatus : std::uint8_t { Tentative, Confirmed };

struct Track {
  int id{0};
  StateVec x{StateVec::Zero()};
  StateCov P{StateCov::Identity()};
  Time stamp{0};  ///< instant auquel se rapportent x et P
  Time created{0};
  Time last_update{0};  ///< dernière mise à jour par une mesure
  TrackStatus status{TrackStatus::Tentative};
  int hits{0};
  int moving_hits{0};               ///< détections radar montrant un objet qui se déplace
  double existence{0.5};            ///< probabilité que l'objet existe
  double vehicle_probability{0.2};  ///< probabilité que ce soit un véhicule
  std::uint32_t sensor_mask{0};     ///< bit i : déjà mise à jour par le capteur i
  Time last_class_hit{-1e18};
  Time last_class_miss{-1e18};
  Time last_motion{-1e18};  ///< dernière mesure montrant un déplacement

  Vec3 position() const { return x.head<3>(); }
  Vec3 velocity() const { return x.tail<3>(); }
  bool confirmed() const { return status == TrackStatus::Confirmed; }
};

}  // namespace perception::tracking
