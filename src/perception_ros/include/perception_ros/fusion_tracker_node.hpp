/// @file fusion_tracker_node.hpp
/// @brief Nœud de fusion : synchronisation des flux et pistage multi-cibles.
#pragma once

#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <variant>
#include <visualization_msgs/msg/marker_array.hpp>

#include "perception_core/sync/ego_motion.hpp"
#include "perception_core/sync/reorder_buffer.hpp"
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
class FusionTrackerNode : public rclcpp::Node {
 public:
  explicit FusionTrackerNode(const rclcpp::NodeOptions& options);

 private:
  using LidarMsg = perception_msgs::msg::Detection3DArray;
  using RadarMsg = perception_msgs::msg::RadarScan;
  using ThermalMsg = perception_msgs::msg::BearingArray;
  using Scan =
      std::variant<LidarMsg::ConstSharedPtr, RadarMsg::ConstSharedPtr, ThermalMsg::ConstSharedPtr>;

  /// Contexte commun à la conversion d'un scan en mesures monde.
  struct ScanContext {
    double stamp;
    perception::Pose world_T_base;
    perception::Vec3 ego_velocity;
  };

  perception::tracking::TrackerParams loadTrackerParams();
  void enqueue(double stamp, Scan scan);
  void step();

  std::vector<perception::tracking::Measurement> toMeasurements(const LidarMsg& msg,
                                                                const ScanContext& ctx);
  std::vector<perception::tracking::Measurement> toMeasurements(const RadarMsg& msg,
                                                                const ScanContext& ctx);
  std::vector<perception::tracking::Measurement> toMeasurements(const ThermalMsg& msg,
                                                                const ScanContext& ctx);

  void publish();
  visualization_msgs::msg::MarkerArray makeMarkers(
      const std::vector<perception::tracking::Track>& tracks,
      const std_msgs::msg::Header& header) const;

  std::string world_frame_;
  double lidar_min_sigma_{0.1};
  perception::sync::ReorderBuffer<Scan> reorder_;
  perception::sync::EgoMotion ego_;
  perception::tracking::MultiTargetTracker tracker_;
  std::unique_ptr<StaticTfCache> tf_;

  rclcpp::Publisher<perception_msgs::msg::TrackArray>::SharedPtr tracks_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_publisher_;
  rclcpp::Subscription<LidarMsg>::SharedPtr lidar_subscription_;
  rclcpp::Subscription<RadarMsg>::SharedPtr radar_subscription_;
  rclcpp::Subscription<ThermalMsg>::SharedPtr thermal_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace perception_ros
