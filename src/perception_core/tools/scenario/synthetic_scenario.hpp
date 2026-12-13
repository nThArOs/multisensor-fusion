/// @file synthetic_scenario.hpp
/// @brief Scénario synthétique reproductible, hors simulateur.
///
/// Un porteur mobile équipé d'un lidar, d'un radar et d'une caméra infrarouge observe
/// deux cibles qui se croisent. Sert aux tests d'intégration et à `fusion_demo`.
#pragma once

#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "perception_core/radar/radar_simulator.hpp"
#include "perception_core/tracking/multi_target_tracker.hpp"

namespace perception::scenario {

enum SensorId : int { kLidar = 0, kRadar = 1, kCamera = 2 };

struct ScenarioConfig {
  bool use_lidar{true};
  bool use_radar{true};
  bool use_camera{true};
  double duration_s{20.0};
  double lidar_range{60.0};    ///< m
  double lidar_sigma{0.15};    ///< m, bruit du centroïde
  double camera_hfov{1.5708};  ///< rad
  double camera_vfov{0.9};     ///< rad
  double camera_sigma{0.001};  ///< rad
  unsigned seed{3};
};

/// Cible à vitesse constante.
struct GroundTruth {
  Vec3 initial_position;
  Vec3 velocity;
  Vec3 positionAt(double t) const { return initial_position + velocity * t; }
};

/// Qualité du pistage en régime établi (seconde moitié du scénario).
struct Score {
  double rmse_position{0};
  double rmse_velocity{0};
  int confirmed_tracks_at_end{0};
  int id_switches{0};
};

using ScanCallback = std::function<void(Time, const std::vector<tracking::Measurement>&)>;

class SyntheticScenario {
 public:
  explicit SyntheticScenario(const ScenarioConfig& config);

  /// @brief Génère les scans dans l'ordre chronologique.
  void run(const ScanCallback& on_scan);

  /// @brief Rejoue le scénario dans un pisteur et mesure les erreurs.
  Score evaluate(const tracking::TrackerParams& params = {});

  const std::vector<GroundTruth>& targets() const { return targets_; }

 private:
  static Vec3 egoPosition(double t) { return {0.5 * t, 0.0, 0.0}; }
  static Vec3 egoVelocity() { return {0.5, 0.0, 0.0}; }
  static tracking::SensorState sensorAt(double t, const Vec3& mount);

  std::vector<tracking::Measurement> lidarScan(double t);
  std::vector<tracking::Measurement> radarScan(double t);
  std::vector<tracking::Measurement> cameraScan(double t);

  ScenarioConfig config_;
  std::vector<GroundTruth> targets_;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
  radar::RadarSimulator radar_;

  const Vec3 lidar_mount_{0, 0, 2};
  const Vec3 radar_mount_{1, 0, 1};
  const Vec3 camera_mount_{0.5, 0, 2};
};

// ------------------------------------------------------------------------- implémentation --

namespace detail {
inline radar::RadarParams scenarioRadarParams() {
  radar::RadarParams p;
  p.fov_azimuth = 2.0944;  // 120°
  p.clutter_per_scan = 1.5;
  return p;
}
}  // namespace detail

inline SyntheticScenario::SyntheticScenario(const ScenarioConfig& config)
    : config_(config),
      targets_{{Vec3(40, 8, 1), Vec3(0, -0.8, 0)}, {Vec3(45, -8, 1.5), Vec3(0, 0.8, 0)}},
      rng_(config.seed),
      radar_(detail::scenarioRadarParams(), config.seed + 11) {}

inline tracking::SensorState SyntheticScenario::sensorAt(double t, const Vec3& mount) {
  tracking::SensorState s;
  s.world_T_sensor.translation() = egoPosition(t) + mount;
  s.velocity = egoVelocity();
  return s;
}

inline std::vector<tracking::Measurement> SyntheticScenario::lidarScan(double t) {
  std::vector<tracking::Measurement> scan;
  const Vec3 origin = sensorAt(t, lidar_mount_).world_T_sensor.translation();
  for (const auto& target : targets_) {
    const Vec3 p = target.positionAt(t);
    if ((p - origin).norm() > config_.lidar_range) continue;
    tracking::CartesianMeasurement c;
    c.position = p + config_.lidar_sigma * Vec3(gauss_(rng_), gauss_(rng_), gauss_(rng_));
    c.covariance = Mat3::Identity() * config_.lidar_sigma * config_.lidar_sigma;
    scan.push_back({t, kLidar, c});
  }
  return scan;
}

inline std::vector<tracking::Measurement> SyntheticScenario::radarScan(double t) {
  std::vector<radar::SimTarget> sim;
  for (const auto& target : targets_) sim.push_back({target.positionAt(t), target.velocity, 20.0});
  const auto sensor = sensorAt(t, radar_mount_);
  const auto& p = radar_.params();

  std::vector<tracking::Measurement> scan;
  for (const auto& d : radar_.scan(sensor.world_T_sensor, sensor.velocity, sim)) {
    tracking::RadarMeasurement m;
    m.sensor = sensor;
    m.detection = d;
    m.sigma_range = p.sigma_range;
    m.sigma_azimuth = p.sigma_azimuth;
    m.sigma_elevation = p.sigma_elevation;
    m.sigma_range_rate = p.sigma_range_rate;
    scan.push_back({t, kRadar, m});
  }
  return scan;
}

inline std::vector<tracking::Measurement> SyntheticScenario::cameraScan(double t) {
  const auto sensor = sensorAt(t, camera_mount_);
  std::vector<tracking::Measurement> scan;
  for (const auto& target : targets_) {
    const Vec3 s = cartesianToSpherical(sensor.world_T_sensor.inverse() * target.positionAt(t));
    if (std::abs(s(1)) > 0.5 * config_.camera_hfov || std::abs(s(2)) > 0.5 * config_.camera_vfov) {
      continue;
    }
    tracking::BearingMeasurement b;
    b.sensor = sensor;
    b.detection.azimuth = s(1) + config_.camera_sigma * gauss_(rng_);
    b.detection.elevation = s(2) + config_.camera_sigma * gauss_(rng_);
    b.sigma_azimuth = b.sigma_elevation = config_.camera_sigma;
    scan.push_back({t, kCamera, b});
  }
  return scan;
}

inline void SyntheticScenario::run(const ScanCallback& on_scan) {
  constexpr double kTick = 0.01;  // s
  const int ticks = static_cast<int>(config_.duration_s / kTick);
  for (int k = 1; k <= ticks; ++k) {
    const double t = k * kTick;
    if (config_.use_lidar && k % 10 == 0) on_scan(t, lidarScan(t));   // 10 Hz
    if (config_.use_radar && k % 7 == 0) on_scan(t, radarScan(t));    // ~14 Hz
    if (config_.use_camera && k % 4 == 0) on_scan(t, cameraScan(t));  // 25 Hz
  }
}

inline Score SyntheticScenario::evaluate(const tracking::TrackerParams& params) {
  tracking::MultiTargetTracker tracker(params);
  std::vector<int> last_id(targets_.size(), -1);
  Score score;
  double sum_sq_pos = 0, sum_sq_vel = 0;
  int samples = 0;

  run([&](Time t, const std::vector<tracking::Measurement>& scan) {
    tracker.processScan(t, scan);
    if (t < 0.5 * config_.duration_s) return;  // on attend le régime établi

    const auto tracks = tracker.tracksAt(t);
    for (std::size_t g = 0; g < targets_.size(); ++g) {
      // Piste confirmée la plus proche de la cible, à moins de 5 m.
      const tracking::Track* best = nullptr;
      double best_dist = 5.0;
      for (const auto& track : tracks) {
        const double d = (track.position() - targets_[g].positionAt(t)).norm();
        if (d < best_dist) {
          best_dist = d;
          best = &track;
        }
      }
      if (!best) continue;
      sum_sq_pos += best_dist * best_dist;
      sum_sq_vel += (best->velocity() - targets_[g].velocity).squaredNorm();
      ++samples;
      if (last_id[g] >= 0 && last_id[g] != best->id) ++score.id_switches;
      last_id[g] = best->id;
    }
  });

  score.rmse_position = samples ? std::sqrt(sum_sq_pos / samples) : 1e9;
  score.rmse_velocity = samples ? std::sqrt(sum_sq_vel / samples) : 1e9;
  score.confirmed_tracks_at_end = static_cast<int>(tracker.tracksAt(tracker.lastStamp()).size());
  return score;
}

}  // namespace perception::scenario
