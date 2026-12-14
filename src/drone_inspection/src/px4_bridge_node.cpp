/// @file px4_bridge_node.cpp
#include "drone_inspection/px4_bridge_node.hpp"

#include <cmath>
#include <limits>
#include <rclcpp_components/register_node_macro.hpp>

#include "perception_core/common/frames.hpp"
#include "perception_core/inspection/px4_odometry.hpp"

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
  const double ack_timeout = declare_parameter("command_ack_timeout", 1.0);
  const int attempts = static_cast<int>(declare_parameter("command_max_attempts", 10));
  offboard_cmd_ = arm_cmd_ = land_cmd_ = perception::planning::CommandRetry(ack_timeout, attempts);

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
  ack_sub_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
      declare_parameter("vehicle_command_ack_topic", "/fmu/out/vehicle_command_ack"), px4_qos,
      [this](px4_msgs::msg::VehicleCommandAck::ConstSharedPtr msg) { onCommandAck(*msg); });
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
          land_requested_ = true;  // envoyé, et renvoyé si besoin, par onTimer
        }
      });

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { onTimer(); });
}

uint64_t Px4BridgeNode::px4Timestamp() const {
  return static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);  // µs
}

void Px4BridgeNode::onOdometry(const px4_msgs::msg::VehicleOdometry& msg) {
  const auto state = perception::inspection::px4OdometryToEnu(msg);
  if (!state) {
    // Rien n'est publié : le navigateur le voit comme une perte d'odométrie.
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Odométrie PX4 refusée (pose_frame=%u, velocity_frame=%u ou NaN)",
                         msg.pose_frame, msg.velocity_frame);
    return;
  }
  const perception::Vec3& p_enu = state->position;
  const Eigen::Quaterniond& q = state->world_q_base;
  const perception::Vec3& w_flu = state->angular_velocity_body;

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
  const perception::Vec3& v_body = state->velocity_body;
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
  const double t = now().seconds();
  if (land_requested_) {
    // Jusqu'à l'acquittement, on continue les consignes (vitesse nulle). Essais épuisés :
    // on se tait et le failsafe « perte offboard » de PX4 prend le relais.
    if (land_cmd_.accepted()) return;  // PX4 gère l'atterrissage seul
    if (land_cmd_.shouldSend(t)) sendVehicleCommand(VehicleCommand::VEHICLE_CMD_NAV_LAND);
    if (land_cmd_.failed(t)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "PX4 n'acquitte pas l'atterrissage : arrêt des consignes");
      return;
    }
  }

  // 1. Mode offboard en vitesse (à publier en continu, > 2 Hz).
  px4_msgs::msg::OffboardControlMode mode{};
  mode.timestamp = px4Timestamp();
  mode.velocity = true;
  offboard_pub_->publish(mode);

  // 2. Consigne : vitesse ENU -> NED ; sans consigne récente, vol stationnaire.
  const bool fresh = !land_requested_ && (now() - last_cmd_time_).seconds() < command_timeout_s_;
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

  // 3. Après ~1 s de consignes : passage en offboard, puis armement une fois acquitté.
  // Une commande acceptée n'est jamais renvoyée (le pilote garde la main ensuite).
  if (setpoint_counter_ < 20) ++setpoint_counter_;
  if (!auto_arm_ || !fresh || setpoint_counter_ < 20) return;
  if (!offboard_cmd_.accepted()) {
    if (offboard_cmd_.shouldSend(t)) {
      RCLCPP_INFO(get_logger(), "Demande du mode offboard");
      sendVehicleCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.f, 6.f);  // 6 = offboard
    }
  } else if (arm_cmd_.shouldSend(t)) {
    RCLCPP_INFO(get_logger(), "Demande d'armement");
    sendVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f);
  }
  if (offboard_cmd_.failed(t) || arm_cmd_.failed(t)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                          "Offboard ou armement non acquitté par PX4 : abandon");
  }
}

void Px4BridgeNode::onCommandAck(const px4_msgs::msg::VehicleCommandAck& msg) {
  // Les réponses destinées à la station sol ne nous concernent pas.
  if (msg.target_system != 1 || msg.target_component != 1) return;
  if (msg.result != px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
    RCLCPP_WARN(get_logger(), "Commande %u refusée par PX4 (résultat %u)",
                static_cast<unsigned>(msg.command), static_cast<unsigned>(msg.result));
    return;
  }
  if (msg.command == VehicleCommand::VEHICLE_CMD_DO_SET_MODE) offboard_cmd_.accept();
  if (msg.command == VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM) arm_cmd_.accept();
  if (msg.command == VehicleCommand::VEHICLE_CMD_NAV_LAND) land_cmd_.accept();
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
