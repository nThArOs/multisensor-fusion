/// @file navigation_node.cpp
/// @brief Évitement : points lidar + pistes mobiles -> commande de vitesse du porteur.
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "perception_core/navigation/obstacle_avoider.hpp"
#include "perception_msgs/msg/track_array.hpp"
#include "perception_ros/conversions.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

class NavigationNode : public rclcpp::Node {
 public:
  explicit NavigationNode(const rclcpp::NodeOptions& options) : Node("navigation", options) {
    tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));
    perception::nav::AvoiderParams p;
    p.cruise_speed = declare_parameter("cruise_speed", p.cruise_speed);
    p.margin = declare_parameter("margin", p.margin);
    lane_y_ = declare_parameter("lane_y", 0.0);
    avoider_ = perception::nav::ObstacleAvoider(p);

    command_ = create_publisher<geometry_msgs::msg::Twist>("/model/ego/cmd_vel", 10);
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          world_T_base_ = toOdometrySample(*m).world_T_base;
          has_odom_ = true;
        });
    tracks_ = create_subscription<perception_msgs::msg::TrackArray>(
        "fusion/tracks", 10,
        [this](perception_msgs::msg::TrackArray::ConstSharedPtr m) { last_tracks_ = m; });
    points_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "lidar/points", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onPoints(*m); });
  }

 private:
  void onPoints(const sensor_msgs::msg::PointCloud2& msg) {
    const auto base_T_lidar = tf_->baseToFrame(msg.header.frame_id);
    if (!base_T_lidar || !has_odom_) return;
    std::vector<perception::PointXYZI> cloud;
    toPointCloud(msg, cloud);
    std::vector<perception::Vec3> obstacles;
    for (const auto& q : cloud) {
      const perception::Vec3 p = *base_T_lidar * perception::Vec3(q.x, q.y, q.z);
      // Hors sol et sous les capteurs. Le porteur est sous le champ du lidar : un point proche
      // est un vrai obstacle, à ne surtout pas écarter.
      const double r = p.head<2>().norm();
      if (p.z() > 0.25 && p.z() < 2.8 && r > 0.6 && r < 20.0) obstacles.push_back(p);
    }

    std::vector<perception::nav::MovingObstacle> movers;
    const perception::Pose base_T_world = world_T_base_.inverse();
    if (last_tracks_) {
      for (const auto& t : last_tracks_->tracks) {
        movers.push_back(
            {base_T_world * perception::Vec3(t.position.x, t.position.y, t.position.z),
             base_T_world.linear() * perception::Vec3(t.velocity.x, t.velocity.y, t.velocity.z)});
      }
    }
    const double yaw = std::atan2(world_T_base_.linear()(1, 0), world_T_base_.linear()(0, 0));
    // Vise un point 10 m plus loin sur l'axe : après un détour, le porteur revient sur sa route.
    const double goal_yaw = std::atan2(lane_y_ - world_T_base_.translation().y(), 10.0);
    const double error = std::remainder(goal_yaw - yaw, 2.0 * M_PI);
    const auto cmd = avoider_.update(obstacles, movers, std::max(-1.5, std::min(1.5, error)));

    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.speed;
    twist.angular.z = cmd.yaw_rate;
    command_->publish(twist);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "cap %.0f deg, voie libre %.1f m, vitesse %.1f m/s",
                         cmd.heading * 180.0 / M_PI, cmd.clearance, cmd.speed);
  }

  std::unique_ptr<StaticTfCache> tf_;
  perception::nav::ObstacleAvoider avoider_;
  perception::Pose world_T_base_{perception::Pose::Identity()};
  bool has_odom_{false};
  double lane_y_{0.0};  ///< m, axe à suivre vers +x
  perception_msgs::msg::TrackArray::ConstSharedPtr last_tracks_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<perception_msgs::msg::TrackArray>::SharedPtr tracks_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
};

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::NavigationNode)
