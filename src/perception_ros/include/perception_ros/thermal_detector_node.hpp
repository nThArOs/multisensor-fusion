/// @file thermal_detector_node.hpp
/// @brief Nœud optronique IR : image thermique -> gisement / site des points chauds.
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "perception_core/thermal/hotspot_detector.hpp"
#include "perception_msgs/msg/bearing_array.hpp"

namespace perception_ros {

class ThermalDetectorNode : public rclcpp::Node {
 public:
  explicit ThermalDetectorNode(const rclcpp::NodeOptions& options);

 private:
  void onCameraInfo(const sensor_msgs::msg::CameraInfo& info);
  void onImage(const sensor_msgs::msg::Image& image);
  /// Décode l'image en températures (K) dans `temperature_` ; false si encodage inconnu.
  bool decode(const sensor_msgs::msg::Image& image);

  perception::thermal::HotspotParams params_;
  double resolution_{0.01};  ///< K par unité, images 16 bits de Gazebo
  double pixel_sigma_{0.7};  ///< px, incertitude du centroïde
  std::unique_ptr<perception::thermal::HotspotDetector> detector_;
  std::vector<float> temperature_;
  rclcpp::TimerBase::SharedPtr backend_timer_;
  rclcpp::Publisher<perception_msgs::msg::BearingArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
};

}  // namespace perception_ros
