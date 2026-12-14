/// @file calibration_node.hpp
/// @brief Calibration en ligne à partir des cibles de la scène (sans mire).
#pragma once

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>

#include "perception_core/calibration/extrinsic_calibrator.hpp"
#include "perception_core/calibration/time_offset.hpp"
#include "perception_msgs/msg/bearing_array.hpp"
#include "perception_msgs/msg/detection3_d_array.hpp"
#include "perception_msgs/msg/radar_scan.hpp"
#include "perception_ros/static_tf_cache.hpp"

namespace perception_ros {

/// @brief Ouvre un fichier en écriture en créant son dossier (hors Docker, /tmp/results n'existe
///        pas). Le flux renvoyé est en erreur si l'écriture est impossible.
inline std::ofstream openWithParents(const std::string& path) {
  std::error_code ignored;  // l'échec se voit à l'état du flux
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ignored);
  return std::ofstream(path);
}

/// @brief Estime et contrôle les extrinsèques pendant que la scène tourne.
///
///  - base_link <- radar : paires lidar/radar synchronisées par `ApproximateTime`,
///    puis `ExtrinsicCalibrator` (association / Umeyama-RANSAC itératifs) ;
///  - décalage temporel radar vs lidar : alignement des séries de distance d'une cible ;
///  - caméra IR : résidu angulaire entre gisements mesurés et centroïdes lidar.
/// Le résultat est écrit dans un YAML réutilisable comme extrinsèques nominales.
class CalibrationNode : public rclcpp::Node {
 public:
  explicit CalibrationNode(const rclcpp::NodeOptions& options);

 private:
  using LidarMsg = perception_msgs::msg::Detection3DArray;
  using RadarMsg = perception_msgs::msg::RadarScan;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<LidarMsg, RadarMsg>;

  /// Résultat courant, écrit dans le fichier de sortie.
  struct Report {
    perception::calib::RigidFit radar;
    std::optional<perception::calib::TimeOffset> radar_time_offset;
    std::optional<double> camera_residual_mrad;
  };

  void onSynchronizedPair(const LidarMsg::ConstSharedPtr& lidar,
                          const RadarMsg::ConstSharedPtr& radar);
  void onLidar(const LidarMsg::ConstSharedPtr& msg);
  void onRadar(const RadarMsg::ConstSharedPtr& msg);
  void onBearings(const perception_msgs::msg::BearingArray& msg);
  void solve();
  std::optional<perception::calib::TimeOffset> estimateRadarLatency(
      const perception::Vec3& radar_position) const;
  void writeReport(const Report& report) const;

  std::string radar_frame_, camera_frame_, output_file_;
  std::size_t min_pairs_{50};
  perception::calib::ExtrinsicCalibratorOptions calibrator_options_;
  double lidar_max_extent_{0.0};  ///< m, taille maximale d'un objet servant à calibrer (0 : tous)
  std::optional<perception::calib::ExtrinsicCalibrator> calibrator_;

  std::deque<std::pair<double, perception::Vec3>> isolated_lidar_targets_;
  std::deque<RadarMsg::ConstSharedPtr> radar_history_;
  std::vector<perception::Vec3> last_lidar_targets_;
  double camera_residual_sum_{0};
  std::size_t camera_residual_count_{0};

  std::unique_ptr<StaticTfCache> tf_;
  message_filters::Subscriber<LidarMsg> lidar_subscription_;
  message_filters::Subscriber<RadarMsg> radar_subscription_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  rclcpp::Subscription<perception_msgs::msg::BearingArray>::SharedPtr thermal_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace perception_ros
