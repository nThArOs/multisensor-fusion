/// @file radar_simulator.hpp
/// @brief Radar simulé à partir de la vérité terrain (Gazebo n'a pas de capteur radar).
#pragma once

#include <random>
#include <vector>

#include "perception_core/radar/radar_model.hpp"

namespace perception::radar {

/// Cible vue par le simulateur (repère monde).
struct SimTarget {
  Vec3 position{Vec3::Zero()};
  Vec3 velocity{Vec3::Zero()};
  double rcs_m2{10.0};  ///< surface équivalente radar
};

/// @brief Génère des scans réalistes : champ de vue, Pd(SNR), bruit gaussien, clutter.
class RadarSimulator {
 public:
  explicit RadarSimulator(const RadarParams& params, unsigned seed = 1);

  /// @param add_noise false = mesures idéales, sans non-détection ni fausse alarme
  std::vector<RadarDetection> scan(const Pose& world_T_radar, const Vec3& radar_velocity,
                                   const std::vector<SimTarget>& targets, bool add_noise = true);

  const RadarParams& params() const { return params_; }

 private:
  void addNoise(RadarDetection& detection);
  void appendClutter(std::vector<RadarDetection>& detections);

  RadarParams params_;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
  std::uniform_real_distribution<double> uniform_{0.0, 1.0};
};

}  // namespace perception::radar
