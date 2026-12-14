/// @file scenario_driver_node.cpp
#include "perception_ros/scenario_driver_node.hpp"

#include <cmath>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace perception_ros {

ScenarioDriverNode::ScenarioDriverNode(const rclcpp::NodeOptions& options)
    : Node("scenario_driver", options) {
  // twists[4i .. 4i+3] = (vx, vy, vz, wz) du modèle i, dans son propre repère.
  const auto models = declare_parameter("models", std::vector<std::string>{});
  const auto twists = declare_parameter("twists", std::vector<double>{});
  const auto amplitudes = declare_parameter("weave_amplitude", std::vector<double>{});
  const auto periods = declare_parameter("weave_period", std::vector<double>{});

  // En mode autonome, le porteur est commandé par le nœud de navigation.
  const bool autonomous = declare_parameter("autonomous", false);
  for (std::size_t i = 0; i < models.size(); ++i) {
    if (autonomous && models[i] == "ego") continue;
    ModelCommand cmd;
    if (twists.size() >= 4 * (i + 1)) {
      cmd.base.linear.x = twists[4 * i];
      cmd.base.linear.y = twists[4 * i + 1];
      cmd.base.linear.z = twists[4 * i + 2];
      cmd.base.angular.z = twists[4 * i + 3];
    }
    if (i < amplitudes.size()) cmd.weave_amplitude = amplitudes[i];
    if (i < periods.size()) cmd.weave_period = periods[i];
    cmd.publisher =
        create_publisher<geometry_msgs::msg::Twist>("/model/" + models[i] + "/cmd_vel", 10);
    commands_.push_back(std::move(cmd));
  }

  start_time_ = get_clock()->now().seconds();
  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05),
                                [this] { onTimer(); });
}

void ScenarioDriverNode::onTimer() {
  const double t = get_clock()->now().seconds() - start_time_;
  for (const auto& cmd : commands_) {
    geometry_msgs::msg::Twist twist = cmd.base;
    twist.angular.z += cmd.weave_amplitude * std::sin(2.0 * M_PI * t / cmd.weave_period);
    cmd.publisher->publish(twist);
  }
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::ScenarioDriverNode)
