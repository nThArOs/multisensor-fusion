/// @file diagnostics.hpp
/// @brief État de santé publié sur /diagnostics.
#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <functional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "perception_core/gpu/fallback.hpp"

namespace perception_ros {

inline diagnostic_msgs::msg::DiagnosticStatus makeStatus(const std::string& name,
                                                         unsigned char level,
                                                         const std::string& message) {
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = name;
  status.level = level;
  status.message = message;
  return status;
}

/// @brief Publie à 1 Hz le backend de calcul d'un détecteur : WARN après un repli sur le CPU.
/// @param backend renvoie le nom du backend, ou une chaîne vide s'il n'existe pas encore
inline rclcpp::TimerBase::SharedPtr reportBackend(rclcpp::Node& node,
                                                  std::function<std::string()> backend) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  auto publisher = node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  return rclcpp::create_timer(
      &node, node.get_clock(), rclcpp::Duration::from_seconds(1.0), [&node, publisher, backend] {
        const std::string name = backend();
        if (name.empty()) return;
        const bool degraded = name == perception::gpu::kFallbackBackendName;
        diagnostic_msgs::msg::DiagnosticArray msg;
        msg.header.stamp = node.get_clock()->now();
        msg.status.push_back(
            makeStatus(std::string(node.get_name()) + ": backend",
                       degraded ? DiagnosticStatus::WARN : DiagnosticStatus::OK,
                       degraded ? "erreur GPU : repli sur le CPU (dégradé)" : name));
        publisher->publish(msg);
      });
}

}  // namespace perception_ros
