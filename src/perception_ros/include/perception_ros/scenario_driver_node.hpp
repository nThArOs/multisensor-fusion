/// @file scenario_driver_node.hpp
/// @brief Consignes de vitesse pour le porteur et les cibles du monde Gazebo.
#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace perception_ros {

/// @brief Publie un Twist constant (+ lacet sinusoïdal optionnel) par modèle,
///        consommé par le plugin VelocityControl de Gazebo.
class ScenarioDriverNode : public rclcpp::Node {
 public:
  explicit ScenarioDriverNode(const rclcpp::NodeOptions& options);

 private:
  struct ModelCommand {
    geometry_msgs::msg::Twist base;  ///< consigne dans le repère du modèle
    double weave_amplitude{0};       ///< rad/s
    double weave_period{10};         ///< s
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher;
  };

  void onTimer();

  std::vector<ModelCommand> commands_;
  double start_time_{0};
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace perception_ros
