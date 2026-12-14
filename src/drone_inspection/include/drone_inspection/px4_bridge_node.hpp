/// @file px4_bridge_node.hpp
/// @brief Pont PX4 <-> ROS 2 : odométrie en ENU, consignes de vitesse en mode offboard.
#pragma once

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>

#include "perception_core/planning/command_retry.hpp"

namespace drone_inspection {

/// @brief Traduit les conventions PX4 (NED/FRD, microsecondes) en conventions ROS
///        (ENU/FLU) dans les deux sens.
///
/// Entrées ROS : `drone/cmd_vel` (vitesse ENU monde), `drone/cmd_yaw` (cap ENU),
/// `drone/land`. Sorties : `drone/odom` + TF odom -> base_link, et les topics
/// `/fmu/in/*` de PX4. Le passage en offboard et l'armement suivent la séquence
/// recommandée par PX4 : envoyer des consignes pendant ~1 s avant de les demander.
/// Offboard, armement (seulement après l'offboard) et atterrissage sont renvoyés
/// tant que PX4 ne les a pas acquittés, avec un nombre d'essais borné. Une odométrie
/// PX4 invalide (repère, NaN) n'est pas relayée.
class Px4BridgeNode : public rclcpp::Node {
 public:
  explicit Px4BridgeNode(const rclcpp::NodeOptions& options);

 private:
  void onOdometry(const px4_msgs::msg::VehicleOdometry& msg);
  void onTimer();
  void onCommandAck(const px4_msgs::msg::VehicleCommandAck& msg);
  void sendVehicleCommand(uint16_t command, float param1 = 0.f, float param2 = 0.f);
  uint64_t px4Timestamp() const;

  std::string odom_frame_, base_frame_;
  bool publish_tf_{true}, auto_arm_{true};
  double command_timeout_s_{0.5};

  geometry_msgs::msg::TwistStamped last_cmd_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  double yaw_enu_{0.0};
  bool have_yaw_{false};
  int setpoint_counter_{0};
  perception::planning::CommandRetry offboard_cmd_, arm_cmd_, land_cmd_;
  bool land_requested_{false};

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr cmd_yaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr land_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace drone_inspection
