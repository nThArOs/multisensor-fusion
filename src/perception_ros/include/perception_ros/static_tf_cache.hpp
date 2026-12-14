/// @file static_tf_cache.hpp
/// @brief Accès mis en cache aux extrinsèques statiques (base_link -> capteur).
#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "perception_core/common/types.hpp"

namespace perception_ros {

/// @brief Interroge /tf_static une seule fois par repère, puis sert la valeur mémorisée.
///
/// Les extrinsèques sont constantes pendant l'exécution : inutile de relancer une
/// recherche TF (coûteuse) à chaque message.
class StaticTfCache {
 public:
  StaticTfCache(rclcpp::Node& node, std::string base_frame);

  /// @return `base_T_frame`, ou nullopt si la TF n'est pas encore disponible.
  std::optional<perception::Pose> baseToFrame(const std::string& frame);

  /// @brief Impose une extrinsèque (rejeu hors ligne : rien n'est lu sur /tf_static).
  void set(const std::string& frame, const perception::Pose& base_T_frame) {
    cache_.insert_or_assign(frame, base_T_frame);
  }

  const std::string& baseFrame() const { return base_frame_; }

 private:
  rclcpp::Node& node_;
  std::string base_frame_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::map<std::string, perception::Pose> cache_;
};

}  // namespace perception_ros
