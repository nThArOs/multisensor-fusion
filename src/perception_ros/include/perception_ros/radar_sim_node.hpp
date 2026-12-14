/// @file radar_sim_node.hpp
/// @brief Radar simulé à partir des poses vérité terrain de Gazebo.
#pragma once

#include <map>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "perception_core/radar/radar_simulator.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_msgs/msg/radar_scan.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

class RadarSimNode : public rclcpp::Node {
 public:
  explicit RadarSimNode(const rclcpp::NodeOptions& options);

 private:
  /// Dernier état connu d'une cible (vitesse estimée par différences finies lissées).
  struct TargetState {
    double stamp{0};
    perception::Vec3 position{perception::Vec3::Zero()};
    perception::Vec3 velocity{perception::Vec3::Zero()};
    double rcs_m2{10.0};
    double radius_m{0.0};  ///< demi-taille, pour les occultations et l'étendue
    double center_z{0.0};  ///< m, hauteur du point réfléchissant au-dessus de l'origine du modèle
    bool has_velocity{false};
  };

  perception::radar::RadarParams loadRadarParams();
  void onGroundTruth(const tf2_msgs::msg::TFMessage& msg);
  void onTimer();
  /// Géométrie du décor vue par Gazebo à travers le lidar, ramenée dans le repère radar : elle
  /// sert à masquer les échos derrière les murs et les bâtiments.
  void onCloud(const sensor_msgs::msg::PointCloud2& msg);
  /// Montage réel du radar : paramètre `true_mount_*` s'il existe, sinon TF nominale.
  std::optional<perception::Pose> radarMount();

  std::string radar_frame_;
  std::map<std::string, TargetState> targets_;
  std::vector<perception::radar::SimTarget> static_echoes_;
  double extent_sigma_{0.0};
  std::vector<perception::PointXYZI> cloud_;
  std::optional<perception::Pose> true_mount_;
  double last_truth_{0}, last_odom_{0};
  perception::sync::EgoMotion ego_{0.25};
  std::unique_ptr<perception::radar::RadarSimulator> simulator_;
  std::unique_ptr<StaticTfCache> tf_;
  rclcpp::Publisher<perception_msgs::msg::RadarScan>::SharedPtr publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr truth_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace perception_ros
