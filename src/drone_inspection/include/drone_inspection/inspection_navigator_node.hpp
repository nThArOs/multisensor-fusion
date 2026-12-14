/// @file inspection_navigator_node.hpp
/// @brief Navigation autonome d'inspection : carte 3D, évitement, mission et défauts thermiques.
#pragma once

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "drone_inspection/ros_utils.hpp"
#include "perception_core/inspection/anomaly_mapper.hpp"
#include "perception_core/mapping/voxel_map.hpp"
#include "perception_core/planning/local_planner.hpp"
#include "perception_core/planning/mission.hpp"
#include "perception_core/planning/sensor_watchdog.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_msgs/msg/bearing_array.hpp"

namespace drone_inspection {

/// @brief Boucle de navigation du drone d'inspection.
///
///  - lidar + radar -> carte d'occupation 3D (repère `odom`), chaque scan placé à
///    l'aide de la pose du drone à son horodatage (EgoMotion) ;
///  - mission d'orbites autour de l'ouvrage + planificateur local -> consignes de vitesse ;
///  - détections IR -> géolocalisation des défauts par lancer de rayon dans la carte ;
///  - odométrie ou lidar périmés -> vitesse nulle, puis atterrissage si cela persiste ;
///  - fin de mission -> atterrissage et rapport d'inspection (YAML).
class InspectionNavigatorNode : public rclcpp::Node {
 public:
  explicit InspectionNavigatorNode(const rclcpp::NodeOptions& options);

 private:
  void onOdometry(const nav_msgs::msg::Odometry& msg);
  void onLidar(const sensor_msgs::msg::PointCloud2& msg);
  void onRadar(const sensor_msgs::msg::PointCloud2& msg);
  void onHotspots(const perception_msgs::msg::BearingArray& msg);
  void onControlTimer();
  void publishVisualization();
  void finishMission();
  void publishVelocity(const perception::Vec3& velocity);

  /// Pose monde du capteur `frame` à l'instant `stamp`.
  std::optional<perception::Pose> sensorPose(const std::string& frame, double stamp);

  std::string world_frame_;
  std::string report_file_;
  perception::Vec3 structure_center_{perception::Vec3::Zero()};
  double orbit_radius_{11.0};
  std::vector<double> altitudes_;
  int points_per_orbit_{8};
  double hold_s_{1.0};
  double waypoint_timeout_s_{60.0};

  perception::planning::SensorWatchdog watchdog_;

  perception::sync::EgoMotion ego_{0.3};
  std::optional<perception::Vec3> position_, velocity_;
  std::unique_ptr<perception::mapping::VoxelMap> map_;
  std::unique_ptr<perception::planning::LocalPlanner> planner_;
  std::unique_ptr<perception::planning::MissionManager> mission_;
  perception::inspection::AnomalyMapper anomalies_;
  std::unique_ptr<ExtrinsicsCache> extrinsics_;
  bool mission_done_{false};
  double mission_start_{0};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cmd_yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr land_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_, radar_sub_;
  rclcpp::Subscription<perception_msgs::msg::BearingArray>::SharedPtr hotspot_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, viz_timer_;
};

}  // namespace drone_inspection
