/// @file fusion_tracker_node.hpp
/// @brief Nœud de fusion : synchronisation des flux et pistage multi-cibles.
#pragma once

#include <array>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <variant>
#include <visualization_msgs/msg/marker_array.hpp>

#include "perception_core/sync/ego_motion.hpp"
#include "perception_core/sync/reorder_buffer.hpp"
#include "perception_core/sync/sensor_monitor.hpp"
#include "perception_core/tracking/multi_target_tracker.hpp"
#include "perception_msgs/msg/bearing_array.hpp"
#include "perception_msgs/msg/detection3_d_array.hpp"
#include "perception_msgs/msg/radar_scan.hpp"
#include "perception_msgs/msg/track_array.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

/// @brief Fusionne lidar, radar et caméra IR dans le repère monde.
///
/// Synchronisation :
///  1. chaque scan garde l'horodatage du capteur (pas l'heure de réception) ;
///  2. un `ReorderBuffer` attend `latency_window` puis libère les scans dans l'ordre ;
///  3. la pose du porteur à l'instant exact du scan est interpolée (odométrie) ou
///     propagée par l'IMU, ce qui compense le mouvement propre entre capteurs.
///
/// Les pistes vieillissent sur l'horloge du nœud, même capteurs muets, et la santé de chaque flux
/// (exploité, muet, absent) est publiée sur /diagnostics. `time_offset_<capteur>` (s) est le
/// retard de l'horodatage du capteur : instant réel de la mesure = horodatage - retard.
class FusionTrackerNode : public rclcpp::Node {
 public:
  using LidarMsg = perception_msgs::msg::Detection3DArray;
  using RadarMsg = perception_msgs::msg::RadarScan;
  using ThermalMsg = perception_msgs::msg::BearingArray;

  explicit FusionTrackerNode(const rclcpp::NodeOptions& options);

  /// Entrées du nœud, aussi appelées directement par le rejeu hors ligne. Un capteur absent du
  /// paramètre `sensors` est ignoré.
  void addLidar(LidarMsg::ConstSharedPtr msg);
  void addRadar(RadarMsg::ConstSharedPtr msg);
  void addThermal(ThermalMsg::ConstSharedPtr msg);
  void addCamera(ThermalMsg::ConstSharedPtr msg);
  void addImu(const sensor_msgs::msg::Imu& msg);
  void addOdometry(const nav_msgs::msg::Odometry& msg);
  /// Traite les scans arrivés à échéance à l'instant `now`, puis périme les pistes. Un recul de
  /// `now` (rejeu en boucle, simulation relancée) remet le pistage à zéro.
  /// @return les pistes publiées, ou nullopt tant qu'aucun scan n'a été traité.
  std::optional<perception_msgs::msg::TrackArray> step(double now);
  /// État de chaque flux et du pisteur à l'instant `now`.
  diagnostic_msgs::msg::DiagnosticArray diagnostics(double now);
  StaticTfCache& extrinsics() { return *tf_; }

 private:
  using Scan =
      std::variant<LidarMsg::ConstSharedPtr, RadarMsg::ConstSharedPtr, ThermalMsg::ConstSharedPtr>;

  /// Contexte commun à la conversion d'un scan en mesures monde.
  struct ScanContext {
    double stamp;
    perception::Pose world_T_base;
    perception::Vec3 ego_velocity;
  };

  perception::tracking::TrackerParams loadTrackerParams();
  void enqueue(const std_msgs::msg::Header& header, int sensor, Scan scan);

  /// @return nullopt si le scan est inexploitable (extrinsèque inconnue) : il ne doit alors ni
  ///         nourrir les pistes ni les pénaliser pour n'avoir rien vu.
  using Measurements = std::optional<std::vector<perception::tracking::Measurement>>;
  Measurements toMeasurements(const LidarMsg& msg, const ScanContext& ctx);
  Measurements toMeasurements(const RadarMsg& msg, const ScanContext& ctx);
  Measurements toMeasurements(const ThermalMsg& msg, const ScanContext& ctx);

  perception::tracking::Coverage coverageOf(const Scan& scan, const ScanContext& ctx);
  visualization_msgs::msg::MarkerArray makeMarkers(
      const std::vector<perception::tracking::Track>& tracks,
      const std_msgs::msg::Header& header) const;

  std::string world_frame_;
  bool use_lidar_{false}, use_radar_{false}, use_thermal_{false}, use_camera_{false};
  double lidar_min_sigma_{0.1};
  double latency_window_s_{0.15};
  double sensor_timeout_s_{1.0};
  std::array<double, 4> time_offset_s_{};  ///< indexé par identifiant de capteur
  std::array<perception::sync::SensorMonitor, 4> monitors_;
  perception::sync::SensorMonitor odom_monitor_, imu_monitor_;
  bool odom_received_{false}, imu_received_{false};  ///< depuis le dernier `step`
  std::size_t reported_shed_{0};
  double last_diagnostics_{0.0};
  perception::sync::ReorderBuffer<Scan> reorder_;
  perception::sync::EgoMotion ego_;
  perception::tracking::MultiTargetTracker tracker_;
  std::unique_ptr<StaticTfCache> tf_;

  rclcpp::Publisher<perception_msgs::msg::TrackArray>::SharedPtr tracks_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::Subscription<LidarMsg>::SharedPtr lidar_subscription_;
  rclcpp::Subscription<RadarMsg>::SharedPtr radar_subscription_;
  rclcpp::Subscription<ThermalMsg>::SharedPtr thermal_subscription_;
  rclcpp::Subscription<ThermalMsg>::SharedPtr camera_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace perception_ros
