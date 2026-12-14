/// @file ros_utils.cpp
#include "drone_inspection/ros_utils.hpp"

#include <tf2/exceptions.h>
#include <cmath>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace drone_inspection {

double toSeconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

builtin_interfaces::msg::Time toStamp(double seconds) {
  const auto ns = static_cast<int64_t>(seconds * 1e9);
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return t;
}

std::vector<perception::Vec3> readXyz(const sensor_msgs::msg::PointCloud2& cloud) {
  std::vector<perception::Vec3> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z))
      points.emplace_back(*x, *y, *z);
  }
  return points;
}

sensor_msgs::msg::PointCloud2 makeXyzCloud(const std::vector<perception::Vec3>& points,
                                           const std::string& frame_id,
                                           const builtin_interfaces::msg::Time& stamp) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (const auto& p : points) {
    *x = static_cast<float>(p.x());
    *y = static_cast<float>(p.y());
    *z = static_cast<float>(p.z());
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}

ExtrinsicsCache::ExtrinsicsCache(rclcpp::Node& node, std::string base_frame)
    : node_(node),
      base_frame_(std::move(base_frame)),
      buffer_(std::make_shared<tf2_ros::Buffer>(node.get_clock())),
      listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_)) {}

std::optional<perception::Pose> ExtrinsicsCache::baseToFrame(const std::string& frame) {
  if (frame.empty() || frame == base_frame_) return perception::Pose::Identity();
  if (const auto it = cache_.find(frame); it != cache_.end()) return it->second;
  try {
    const perception::Pose pose =
        tf2::transformToEigen(buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero));
    cache_.emplace(frame, pose);
    return pose;
  } catch (const tf2::TransformException& e) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                         "Extrinsèque %s -> %s indisponible : %s", base_frame_.c_str(),
                         frame.c_str(), e.what());
    return std::nullopt;
  }
}

}  // namespace drone_inspection
