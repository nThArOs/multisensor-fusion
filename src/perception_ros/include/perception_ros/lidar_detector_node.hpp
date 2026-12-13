/// @file lidar_detector_node.hpp
/// @brief Nœud lidar : PointCloud2 -> objets (Detection3DArray dans base_link).
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "perception_core/lidar/lidar_detector.hpp"
#include "perception_msgs/msg/detection3_d_array.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

class LidarDetectorNode : public rclcpp::Node {
 public:
  explicit LidarDetectorNode(const rclcpp::NodeOptions& options);

 private:
  perception::lidar::LidarDetectorConfig loadConfig();
  void onCloud(const sensor_msgs::msg::PointCloud2& msg);

  std::unique_ptr<perception::lidar::LidarDetector> detector_;
  std::unique_ptr<StaticTfCache> tf_;
  std::vector<perception::PointXYZI> cloud_;  ///< réutilisé d'un scan à l'autre
  rclcpp::Publisher<perception_msgs::msg::Detection3DArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace perception_ros
