/// @file static_tf_cache.cpp
#include "perception_ros/static_tf_cache.hpp"

#include <tf2/exceptions.h>

#include "perception_ros/conversions.hpp"

namespace perception_ros {

StaticTfCache::StaticTfCache(rclcpp::Node& node, std::string base_frame)
    : node_(node),
      base_frame_(std::move(base_frame)),
      buffer_(std::make_shared<tf2_ros::Buffer>(node.get_clock())),
      listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_)) {}

std::optional<perception::Pose> StaticTfCache::baseToFrame(const std::string& frame) {
  if (frame.empty() || frame == base_frame_) return perception::Pose::Identity();
  if (const auto it = cache_.find(frame); it != cache_.end()) return it->second;
  try {
    const auto pose = toPose(buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero));
    cache_.emplace(frame, pose);
    return pose;
  } catch (const tf2::TransformException& e) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                         "Extrinsèque %s -> %s indisponible : %s", base_frame_.c_str(),
                         frame.c_str(), e.what());
    return std::nullopt;
  }
}

}  // namespace perception_ros
