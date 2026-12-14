/// @file lidar_detector_node.hpp
/// @brief Nœud lidar : PointCloud2 -> objets (Detection3DArray dans base_link).
#pragma once

#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "perception_core/lidar/lidar_detector.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_msgs/msg/detection3_d_array.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

class LidarDetectorNode : public rclcpp::Node {
 public:
  explicit LidarDetectorNode(const rclcpp::NodeOptions& options);

 public:
  /// Entrées du nœud, aussi appelées directement par le rejeu hors ligne.
  void addOdometry(const nav_msgs::msg::Odometry& msg);
  std::optional<perception_msgs::msg::Detection3DArray> process(
      const sensor_msgs::msg::PointCloud2& msg);
  StaticTfCache& extrinsics() { return *tf_; }

 private:
  perception::lidar::LidarDetectorConfig loadConfig();

  std::unique_ptr<perception::lidar::LidarDetector> detector_;
  std::unique_ptr<StaticTfCache> tf_;
  std::vector<perception::PointXYZI> cloud_;  ///< réutilisé d'un scan à l'autre
  rclcpp::Publisher<perception_msgs::msg::Detection3DArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::TimerBase::SharedPtr backend_timer_;
  double deskew_period_s_{0.0};      ///< 0 : nuage instantané (Gazebo)
  perception::sync::EgoMotion ego_;  ///< pose du porteur, pour la carte d\'espace libre
};

}  // namespace perception_ros
