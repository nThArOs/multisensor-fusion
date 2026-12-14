/// @file px4_bridge_node.cpp
#include "drone_inspection/px4_bridge_node.hpp"

#include <cmath>
#include <limits>
#include <rclcpp_components/register_node_macro.hpp>

#include "perception_core/common/frames.hpp"

namespace drone_inspection {

using px4_msgs::msg::VehicleCommand;
namespace frames = perception::frames;

Px4BridgeNode::Px4BridgeNode(const rclcpp::NodeOptions& options) : Node("px4_bridge", options) {
  odom_frame_ = declare_parameter("odom_frame", "odom");
  base_frame_ = declare_parameter("base_frame", "base_link");
  publish_tf_ = declare_parameter("publish_tf", true);
  auto_arm_ = declare_parameter("auto_arm", true);
  command_timeout_s_ = declare_parameter("command_timeout", 0.5);
  const double rate = declare_parameter("setpoint_rate", 20.0);

  // PX4 publie en « best effort » : les abonnés doivent être compatibles.
  const auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("drone/odom", 20);
  offboard_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      declare_parameter("offboard_mode_topic", "/fmu/in/offboard_control_mode"), 10);
  setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      declare_parameter("trajectory_setpoint_topic", "/fmu/in/trajectory_setpoint"), 10);
  command_pub_ = create_publisher<VehicleCommand>(
      declare_parameter("vehicle_command_topic", "/fmu/in/vehicle_command"), 10);

  odom_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      declare_parameter("vehicle_odometry_topic", "/fmu/out/vehicle_odometry"), px4_qos,
      [this](px4_msgs::msg::VehicleOdometry::ConstSharedPtr msg) { onOdometry(*msg); });
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "drone/cmd_vel", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        last_cmd_ = *msg;
        last_cmd_time_ = now();
      });
  cmd_yaw_sub_ = create_subscription<std_msgs::msg::Float64>(
      "drone/cmd_yaw", 10, [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        yaw_enu_ = msg->data;
        have_yaw_ = true;
      });
  land_sub_ = create_subscription<std_msgs::msg::Empty>(
      "drone/land", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {
        if (!land_requested_) {
          RCLCPP_INFO(get_logger(), "Atterrissage demandé");
          sendVehicleCommand(VehicleCommand::VEHICLE_CMD_NAV_LAND);
          land_requested_ = true;
        }
      });

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { onTimer(); });
}

uint64_t Px4BridgeNode::px4Timestamp() const {
  return static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);  // µs
}

void Px4BridgeNode::onOdometry(const px4_msgs::msg::VehicleOdometry& msg) {
  // PX4 : position et vitesse en NED, attitude q (w, x, y, z) de FRD vers NED.
  const perception::Vec3 p_enu =
      frames::nedToEnu(perception::Vec3(msg.position[0], msg.position[1], msg.position[2]));
  const perception::Vec3 v_enu =
      frames::nedToEnu(perception::Vec3(msg.velocity[0], msg.velocity[1], msg.velocity[2]));
  const Eigen::Quaterniond q_ned_frd(msg.q[0], msg.q[1], msg.q[2], msg.q[3]);
  const perception::Mat3 r_enu_flu = frames::enuFluFromNedFrd(q_ned_frd.normalized());
  const Eigen::Quaterniond q(r_enu_flu);
  const perception::Vec3 w_flu = frames::frdToFlu(
      perception::Vec3(msg.angular_velocity[0], msg.angular_velocity[1], msg.angular_velocity[2]));

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = now();
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = p_enu.x();
  odom.pose.pose.position.y = p_enu.y();
  odom.pose.pose.position.z = p_enu.z();
  odom.pose.pose.orientation.w = q.w();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  // Convention ROS : la vitesse de l'odométrie est exprimée dans le repère du corps.
  const perception::Vec3 v_body = r_enu_flu.transpose() * v_enu;
  odom.twist.twist.linear.x = v_body.x();
  odom.twist.twist.linear.y = v_body.y();
  odom.twist.twist.linear.z = v_body.z();
  odom.twist.twist.angular.x = w_flu.x();
  odom.twist.twist.angular.y = w_flu.y();
  odom.twist.twist.angular.z = w_flu.z();
  odom_pub_->publish(odom);

  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = p_enu.x();
    tf.transform.translation.y = p_enu.y();
    tf.transform.translation.z = p_enu.z();
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }
}

void Px4BridgeNode::onTimer() {
  if (land_requested_) return;  // PX4 gère l'atterrissage seul

  // 1. Mode offboard en vitesse (à publier en continu, > 2 Hz).
  px4_msgs::msg::OffboardControlMode mode{};
  mode.timestamp = px4Timestamp();
  mode.velocity = true;
  offboard_pub_->publish(mode);

  // 2. Consigne : vitesse ENU -> NED ; sans consigne récente, vol stationnaire.
  const bool fresh = (now() - last_cmd_time_).seconds() < command_timeout_s_;
  perception::Vec3 v_enu = perception::Vec3::Zero();
  if (fresh) {
    v_enu = perception::Vec3(last_cmd_.twist.linear.x, last_cmd_.twist.linear.y,
                             last_cmd_.twist.linear.z);
  }
  const perception::Vec3 v_ned = frames::enuToNed(v_enu);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  px4_msgs::msg::TrajectorySetpoint sp{};
  sp.timestamp = px4Timestamp();
  sp.position = {nan, nan, nan};
  sp.acceleration = {nan, nan, nan};
  sp.jerk = {nan, nan, nan};
  sp.velocity = {static_cast<float>(v_ned.x()), static_cast<float>(v_ned.y()),
                 static_cast<float>(v_ned.z())};
  sp.yaw = have_yaw_ ? static_cast<float>(frames::yawEnuToNed(yaw_enu_)) : nan;
  sp.yawspeed = nan;
  setpoint_pub_->publish(sp);

  // 3. Après ~1 s de consignes : passage en offboard puis armement (une seule fois).
  if (setpoint_counter_ < 20) ++setpoint_counter_;
  if (auto_arm_ && fresh && !offboard_requested_ && setpoint_counter_ >= 20) {
    RCLCPP_INFO(get_logger(), "Passage en mode offboard et armement");
    sendVehicleCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.f, 6.f);  // 6 = offboard
    sendVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f);
    offboard_requested_ = true;
  }
}

void Px4BridgeNode::sendVehicleCommand(uint16_t command, float param1, float param2) {
  VehicleCommand msg{};
  msg.timestamp = px4Timestamp();
  msg.command = command;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  command_pub_->publish(msg);
}

}  // namespace drone_inspection

RCLCPP_COMPONENTS_REGISTER_NODE(drone_inspection::Px4BridgeNode)
