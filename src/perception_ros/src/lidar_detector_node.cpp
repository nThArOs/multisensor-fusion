/// @file lidar_detector_node.cpp
#include "perception_ros/lidar_detector_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include "perception_core/gpu/device.hpp"
#include "perception_core/lidar/sweep_motion.hpp"
#include "perception_ros/conversions.hpp"
#include "perception_ros/diagnostics.hpp"

namespace perception_ros {

LidarDetectorNode::LidarDetectorNode(const rclcpp::NodeOptions& options)
    : Node("lidar_detector", options) {
  tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));
  deskew_period_s_ = declare_parameter("deskew_period", 0.0);
  detector_ = std::make_unique<perception::lidar::LidarDetector>(loadConfig());
  RCLCPP_INFO(get_logger(), "Prétraitement lidar sur %s (GPU : %s)", detector_->backend().c_str(),
              perception::gpu::deviceName().c_str());

  backend_timer_ = reportBackend(*this, [this] { return detector_->backend(); });
  publisher_ = create_publisher<perception_msgs::msg::Detection3DArray>("lidar/detections", 10);
  subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "lidar/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        if (const auto out = process(*msg)) publisher_->publish(*out);
      });
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { addOdometry(*m); });
}

void LidarDetectorNode::addOdometry(const nav_msgs::msg::Odometry& msg) {
  const auto odom = toOdometrySample(msg);
  ego_.addOdometry(odom.stamp, odom.world_T_base, odom.velocity_world);
}

perception::lidar::LidarDetectorConfig LidarDetectorNode::loadConfig() {
  perception::lidar::LidarDetectorConfig c;
  c.backend = perception::computeBackendFromString(declare_parameter("backend", "auto"));
  c.preprocess.min_range = declare_parameter("min_range", 1.0);
  c.preprocess.max_range = declare_parameter("max_range", 120.0);
  c.preprocess.min_z = declare_parameter("min_z", -5.0);
  c.preprocess.max_z = declare_parameter("max_z", 15.0);
  c.preprocess.voxel_size = declare_parameter("voxel_size", 0.15);
  c.ground.distance_threshold = declare_parameter("ground_threshold", 0.2);
  c.ground.max_tilt_deg = declare_parameter("ground_max_tilt_deg", 15.0);
  c.cluster.tolerance = declare_parameter("cluster_tolerance", 0.6);
  c.cluster.min_points = static_cast<int>(declare_parameter("cluster_min_points", 5));
  c.cluster.max_extent = declare_parameter("cluster_max_extent", 25.0);
  c.cluster.fit_box = declare_parameter("fit_box", false);
  if (declare_parameter("free_space", true)) c.free_space.emplace();
  return c;
}

std::optional<perception_msgs::msg::Detection3DArray> LidarDetectorNode::process(
    const sensor_msgs::msg::PointCloud2& msg) {
  const auto base_T_lidar = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_lidar) return std::nullopt;

  toPointCloud(msg, cloud_);
  // Sans pose du porteur, les objets sont détectés mais rien ne prouve qu'ils bougent.
  const perception::Time stamp = rclcpp::Time(msg.header.stamp).seconds();
  if (deskew_period_s_ > 0) {
    perception::lidar::SweepMotion([this](perception::Time t) { return ego_.poseAt(t); }, stamp,
                                   deskew_period_s_, *base_T_lidar)
        .deskew(cloud_);
  }
  const auto detections = detector_->detect(cloud_, *base_T_lidar, ego_.poseAt(stamp), stamp);

  perception_msgs::msg::Detection3DArray out;
  out.header.stamp = msg.header.stamp;  // horodatage capteur conservé
  out.header.frame_id = tf_->baseFrame();
  out.detections.reserve(detections.size());
  for (const auto& d : detections) out.detections.push_back(toMsg(d));
  const auto& s = detector_->lastStats();
  RCLCPP_DEBUG(get_logger(), "%zu pts -> %zu voxels -> %zu objets (%.2f / %.2f / %.2f ms)",
               s.input_points, s.voxels, detections.size(), s.preprocess_ms, s.segmentation_ms,
               s.clustering_ms);
  return out;
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::LidarDetectorNode)
