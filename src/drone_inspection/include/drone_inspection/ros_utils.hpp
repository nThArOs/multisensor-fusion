/// @file ros_utils.hpp
/// @brief Outils ROS 2 communs aux nœuds du drone d'inspection.
#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <builtin_interfaces/msg/time.hpp>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>

#include "perception_core/common/types.hpp"

namespace drone_inspection {

double toSeconds(const builtin_interfaces::msg::Time& stamp);
builtin_interfaces::msg::Time toStamp(double seconds);

/// @brief Lit les champs x, y, z d'un nuage (points non finis ignorés).
std::vector<perception::Vec3> readXyz(const sensor_msgs::msg::PointCloud2& cloud);

/// @brief Construit un nuage x, y, z (float32).
sensor_msgs::msg::PointCloud2 makeXyzCloud(const std::vector<perception::Vec3>& points,
                                           const std::string& frame_id,
                                           const builtin_interfaces::msg::Time& stamp);

/// @brief Extrinsèques statiques base_link -> capteur, mises en cache après la 1re lecture.
class ExtrinsicsCache {
 public:
  ExtrinsicsCache(rclcpp::Node& node, std::string base_frame);
  std::optional<perception::Pose> baseToFrame(const std::string& frame);

 private:
  rclcpp::Node& node_;
  std::string base_frame_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::map<std::string, perception::Pose> cache_;
};

}  // namespace drone_inspection
