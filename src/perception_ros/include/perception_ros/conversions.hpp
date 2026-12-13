/// @file conversions.hpp
/// @brief Conversions entre messages ROS 2 et types de perception_core.
#pragma once

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "perception_core/common/sensor_data.hpp"
#include "perception_core/tracking/track.hpp"
#include "perception_msgs/msg/detection3_d.hpp"
#include "perception_msgs/msg/radar_detection.hpp"
#include "perception_msgs/msg/track.hpp"

namespace perception_ros {

// ------------------------------------------------------------------------------- temps --
double toSeconds(const builtin_interfaces::msg::Time& stamp);
builtin_interfaces::msg::Time toStamp(double seconds);

// ----------------------------------------------------------------------------- géométrie --
perception::Pose toPose(const geometry_msgs::msg::TransformStamped& transform);

/// Pose et vitesse (repère monde) du porteur à partir d'une odométrie.
struct OdometrySample {
  double stamp;
  perception::Pose world_T_base;
  perception::Vec3 velocity_world;
};
OdometrySample toOdometrySample(const nav_msgs::msg::Odometry& odom);

// ------------------------------------------------------------------------------ capteurs --
perception::ImuSample toImuSample(const sensor_msgs::msg::Imu& imu);

/// Lit x, y, z (et intensity si présent) ; réutilise la mémoire de `out`.
void toPointCloud(const sensor_msgs::msg::PointCloud2& msg,
                  std::vector<perception::PointXYZI>& out);

perception_msgs::msg::Detection3D toMsg(const perception::LidarDetection& detection);
perception::LidarDetection fromMsg(const perception_msgs::msg::Detection3D& msg);

perception_msgs::msg::RadarDetection toMsg(const perception::RadarDetection& detection);
perception::RadarDetection fromMsg(const perception_msgs::msg::RadarDetection& msg);

perception_msgs::msg::Track toMsg(const perception::tracking::Track& track, double now);

}  // namespace perception_ros
