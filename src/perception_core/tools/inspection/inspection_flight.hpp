/// @file inspection_flight.hpp
/// @brief Vol d'inspection en boucle fermée : capteurs -> carte -> planification -> drone.
#pragma once

#include <cstdio>
#include <functional>
#include <vector>

#include "inspection/inspection_world.hpp"
#include "perception_core/inspection/anomaly_mapper.hpp"
#include "perception_core/planning/local_planner.hpp"
#include "perception_core/planning/mission.hpp"

namespace perception::inspection_sim {

struct FlightConfig {
  double dt{0.05};            ///< s, pas de simulation
  double max_duration{420};   ///< s
  double velocity_tau{0.4};   ///< s, constante de temps du suivi de vitesse
  double max_accel{3.0};      ///< m/s²
  double max_yaw_rate{1.0};   ///< rad/s
  double orbit_radius{11.0};  ///< m
  std::vector<double> altitudes{4.0, 8.0};
  int points_per_orbit{8};
  bool use_radar{true};
  unsigned seed{1};
};

/// Échantillon de trajectoire (pour la visualisation).
struct FlightSample {
  Time t;
  Vec3 position;
  double yaw;
  std::size_t waypoint;
};

struct FlightReport {
  bool mission_completed{false};
  double duration_s{0};
  double path_length_m{0};
  double min_clearance_m{1e9};  ///< distance minimale aux obstacles réels
  int hotspots_total{0};
  int hotspots_found{0};
  double mean_localization_error_m{0};
  int false_anomalies{0};
  std::size_t occupied_voxels{0};
  std::vector<FlightSample> trajectory;
  std::vector<inspection::Anomaly> anomalies;
};

class InspectionFlight {
 public:
  InspectionFlight(InspectionWorld world, FlightConfig config)
      : world_(std::move(world)), config_(config), rng_(config.seed) {}

  FlightReport run() {
    using namespace planning;
    FlightReport report;
    const Vec3 home(0, 0, 0.2);
    MissionManager mission(makeOrbitInspection(home, world_.structure_center, config_.orbit_radius,
                                               config_.altitudes, config_.points_per_orbit, 1.0));
    mapping::VoxelMap map;
    LocalPlanner planner;
    inspection::AnomalyMapper anomalies;
    LidarModel lidar;
    RadarModel radar;
    ThermalCameraModel thermal;

    // Montage des capteurs sur le drone (repère corps FLU).
    const Pose body_T_lidar = poseFromRpy(0, 0, 0, Vec3(0, 0, -0.15));
    const Pose body_T_radar = poseFromRpy(0, 0, 0, Vec3(0.15, 0, -0.05));
    const Pose body_T_camera = poseFromRpy(0, 15.0 * kPi / 180.0, 0, Vec3(0.12, 0, -0.08));

    Vec3 position = home, velocity = Vec3::Zero(), command = Vec3::Zero();
    double yaw = 0.0;
    const int ticks = static_cast<int>(config_.max_duration / config_.dt);

    for (int k = 0; k < ticks; ++k) {
      const double t = k * config_.dt;
      const Pose world_T_body = poseFromRpy(0, 0, yaw, position);

      // --- Perception ---------------------------------------------------------------
      if (k % 4 == 0) {  // lidar 5 Hz
        const Pose w_T_l = world_T_body * body_T_lidar;
        map.insertScan(w_T_l.translation(), lidar.scan(world_, w_T_l, rng_));
      }
      if (config_.use_radar && k % 2 == 0) {  // radar 10 Hz
        map.insertHits(radar.scan(world_, world_T_body * body_T_radar, rng_), 0.5f);
      }
      if (k % 4 == 2) {  // caméra IR 5 Hz
        const Pose w_T_c = world_T_body * body_T_camera;
        for (const auto& d : thermal.observe(world_, w_T_c, rng_)) {
          anomalies.addObservation({t, w_T_c, d}, map);
        }
      }

      // --- Mission et planification (10 Hz) ----------------------------------------------
      const Waypoint* wp = mission.update(position, t);
      if (!wp) {
        report.mission_completed = true;
        report.duration_s = t;
        break;
      }
      if (k % 2 == 0) command = planner.plan(position, velocity, wp->position, map).velocity;

      // --- Dynamique du drone (suivi de vitesse du premier ordre, accélération bornée) ----
      Vec3 accel = (command - velocity) / config_.velocity_tau;
      if (accel.norm() > config_.max_accel) accel *= config_.max_accel / accel.norm();
      velocity += accel * config_.dt;
      const Vec3 step = velocity * config_.dt;
      position += step;
      report.path_length_m += step.norm();
      const double yaw_error = wrapAngle(wp->yaw - yaw);
      yaw += std::clamp(yaw_error, -config_.max_yaw_rate * config_.dt,
                        config_.max_yaw_rate * config_.dt);

      if (position.z() > 1.0) {
        report.min_clearance_m = std::min(report.min_clearance_m, world_.clearance(position));
      }
      if (k % 10 == 0) report.trajectory.push_back({t, position, yaw, mission.index()});
    }
    if (!report.mission_completed) report.duration_s = config_.max_duration;

    // --- Bilan de l'inspection ---------------------------------------------------------
    report.anomalies = anomalies.confirmed();
    report.hotspots_total = static_cast<int>(world_.hotspots.size());
    double error_sum = 0;
    for (const auto& h : world_.hotspots) {
      double best = 1e9;
      for (const auto& a : report.anomalies)
        best = std::min(best, (a.position - h.position).norm());
      if (best < 0.75) {
        ++report.hotspots_found;
        error_sum += best;
      }
    }
    for (const auto& a : report.anomalies) {
      double best = 1e9;
      for (const auto& h : world_.hotspots) best = std::min(best, (a.position - h.position).norm());
      if (best > 1.5) ++report.false_anomalies;
    }
    report.mean_localization_error_m =
        report.hotspots_found ? error_sum / report.hotspots_found : 0.0;
    report.occupied_voxels = map.numOccupied();
    return report;
  }

 private:
  InspectionWorld world_;
  FlightConfig config_;
  std::mt19937 rng_;
};

}  // namespace perception::inspection_sim
