/// @file calibration_node.cpp
#include "perception_ros/calibration_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <utility>

#include "perception_core/common/geometry.hpp"
#include "perception_core/radar/radar_model.hpp"
#include "perception_ros/conversions.hpp"

namespace perception_ros {
namespace {

constexpr std::size_t kHistorySize = 3000;
constexpr double kMaxBearingResidual = 0.05;  ///< rad (≈ 3°) : au-delà, association rejetée

template <class Container>
void pushBounded(Container& c, typename Container::value_type value) {
  c.push_back(std::move(value));
  if (c.size() > kHistorySize) c.pop_front();
}

}  // namespace

CalibrationNode::CalibrationNode(const rclcpp::NodeOptions& options)
    : Node("calibration", options) {
  tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));
  radar_frame_ = declare_parameter("radar_frame", "radar_link");
  camera_frame_ = declare_parameter("camera_frame", "thermal_link");
  output_file_ = declare_parameter("output_file", "/tmp/results/calibration_result.yaml");
  min_pairs_ = static_cast<std::size_t>(declare_parameter("min_pairs", 50));
  calibrator_options_.gating_radius = declare_parameter("gating_radius", 3.0);
  calibrator_options_.inlier_threshold = declare_parameter("inlier_threshold", 0.5);
  lidar_max_extent_ = declare_parameter("lidar_max_extent", lidar_max_extent_);
  const double max_interval = declare_parameter("sync_max_interval", 0.05);

  // Paires lidar / radar quasi simultanées pour la calibration spatiale.
  lidar_subscription_.subscribe(this, "lidar/detections", rmw_qos_profile_sensor_data);
  radar_subscription_.subscribe(this, "radar/scan", rmw_qos_profile_sensor_data);
  SyncPolicy policy(30);
  policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(max_interval));
  synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      // const : sinon le constructeur variadique (F0, F1, F2) l'emporte sur celui à politique.
      std::as_const(policy), lidar_subscription_, radar_subscription_);
  synchronizer_->registerCallback(std::bind(&CalibrationNode::onSynchronizedPair, this,
                                            std::placeholders::_1, std::placeholders::_2));

  // Flux bruts (non appariés) pour la calibration temporelle.
  lidar_subscription_.registerCallback(std::function<void(const LidarMsg::ConstSharedPtr&)>(
      [this](const LidarMsg::ConstSharedPtr& msg) { onLidar(msg); }));
  radar_subscription_.registerCallback(std::function<void(const RadarMsg::ConstSharedPtr&)>(
      [this](const RadarMsg::ConstSharedPtr& msg) { onRadar(msg); }));

  thermal_subscription_ = create_subscription<perception_msgs::msg::BearingArray>(
      "thermal/detections", rclcpp::SensorDataQoS(),
      [this](perception_msgs::msg::BearingArray::ConstSharedPtr msg) { onBearings(*msg); });

  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(5.0),
                                [this] { solve(); });
}

void CalibrationNode::onSynchronizedPair(const LidarMsg::ConstSharedPtr& lidar,
                                         const RadarMsg::ConstSharedPtr& radar) {
  if (!calibrator_) {
    const auto nominal = tf_->baseToFrame(radar_frame_);
    if (!nominal) return;
    // A = radar, B = base_link (où sont exprimés les centroïdes lidar) : on estime base_T_radar.
    calibrator_.emplace(*nominal, calibrator_options_);
  }
  std::vector<perception::Vec3> radar_points, lidar_points;
  for (const auto& d : radar->detections) {
    radar_points.push_back(perception::radar::toCartesian(fromMsg(d)));
  }
  // Le lidar ne voit que les faces d'un grand objet : son centroïde n'est pas le point que mesure
  // le radar. Seuls les objets compacts (réflecteur de calibration) servent à l'ajustement.
  std::vector<perception::Vec3> compact_points;
  for (const auto& d : lidar->detections) {
    lidar_points.push_back(fromMsg(d).centroid);
    const double extent = std::max({d.size.x, d.size.y, d.size.z});
    if (lidar_max_extent_ <= 0.0 || extent <= lidar_max_extent_) {
      compact_points.push_back(lidar_points.back());
    }
  }
  calibrator_->addScan(radar_points, compact_points);
  last_lidar_targets_ = std::move(lidar_points);
}

void CalibrationNode::onLidar(const LidarMsg::ConstSharedPtr& msg) {
  // La série temporelle n'est fiable qu'avec une cible isolée (pas d'ambiguïté).
  if (msg->detections.size() != 1) return;
  pushBounded(isolated_lidar_targets_,
              {toSeconds(msg->header.stamp), fromMsg(msg->detections.front()).centroid});
}

void CalibrationNode::onRadar(const RadarMsg::ConstSharedPtr& msg) {
  pushBounded(radar_history_, msg);
}

void CalibrationNode::onBearings(const perception_msgs::msg::BearingArray& msg) {
  if (last_lidar_targets_.empty() || msg.detections.empty()) return;
  const auto base_T_camera =
      tf_->baseToFrame(msg.header.frame_id.empty() ? camera_frame_ : msg.header.frame_id);
  if (!base_T_camera) return;
  const perception::Pose camera_T_base = base_T_camera->inverse();

  for (const auto& b : msg.detections) {
    const perception::Vec3 measured = perception::sphericalToCartesian(1.0, b.azimuth, b.elevation);
    double best = kMaxBearingResidual;
    for (const auto& p : last_lidar_targets_) {
      const perception::Vec3 predicted = (camera_T_base * p).normalized();
      best = std::min(best, std::acos(std::clamp(predicted.dot(measured), -1.0, 1.0)));
    }
    if (best < kMaxBearingResidual) {
      camera_residual_sum_ += best;
      ++camera_residual_count_;
    }
  }
}

std::optional<perception::calib::TimeOffset> CalibrationNode::estimateRadarLatency(
    const perception::Vec3& radar_position) const {
  if (isolated_lidar_targets_.size() < 20) return std::nullopt;

  // Série A : distance radar -> cible vue par le lidar.
  perception::calib::TimeSeries lidar_range;
  for (const auto& [t, p] : isolated_lidar_targets_) {
    lidar_range.emplace_back(t, (p - radar_position).norm());
  }
  // Série B : pour chaque scan radar, la détection dont la distance est la plus
  // proche de celle vue par le lidar (écarte le clutter).
  perception::calib::TimeSeries radar_range;
  for (const auto& scan : radar_history_) {
    const double t = toSeconds(scan->header.stamp);
    const auto nearest =
        std::min_element(lidar_range.begin(), lidar_range.end(), [t](const auto& a, const auto& b) {
          return std::abs(a.first - t) < std::abs(b.first - t);
        });
    double best = 3.0, range = 0.0;  // m
    for (const auto& d : scan->detections) {
      if (std::abs(d.range - nearest->second) < best) {
        best = std::abs(d.range - nearest->second);
        range = d.range;
      }
    }
    if (best < 3.0) radar_range.emplace_back(t, range);
  }
  return perception::calib::estimateTimeOffset(lidar_range, radar_range, 0.5, 0.005);
}

void CalibrationNode::solve() {
  if (!calibrator_ || calibrator_->numPairs() < min_pairs_) {
    RCLCPP_INFO(get_logger(), "Calibration : %zu paires lidar/radar (minimum %zu)",
                calibrator_ ? calibrator_->numPairs() : 0, min_pairs_);
    return;
  }
  const auto fit = calibrator_->solve();
  if (!fit) {
    RCLCPP_WARN(get_logger(), "Calibration : géométrie insuffisante (cibles alignées ?)");
    return;
  }

  Report report{*fit, estimateRadarLatency(fit->transform.translation()), std::nullopt};
  if (camera_residual_count_ > 0) {
    report.camera_residual_mrad = 1e3 * camera_residual_sum_ / camera_residual_count_;
  }

  const perception::Vec3 t = fit->transform.translation();
  const perception::Vec3 ypr = fit->transform.linear().eulerAngles(2, 1, 0);
  RCLCPP_INFO(get_logger(),
              "base_T_radar : xyz = [%.3f %.3f %.3f] m, rpy = [%.4f %.4f %.4f] rad, "
              "rmse = %.3f m (%zu inliers)",
              t.x(), t.y(), t.z(), ypr(2), ypr(1), ypr(0), fit->rmse, fit->num_inliers);
  if (report.radar_time_offset) {
    RCLCPP_INFO(get_logger(), "Décalage temporel radar : %.1f ms",
                1e3 * report.radar_time_offset->offset_s);
  }
  if (report.camera_residual_mrad) {
    RCLCPP_INFO(get_logger(), "Résidu angulaire caméra IR / lidar : %.2f mrad",
                *report.camera_residual_mrad);
  }
  writeReport(report);
}

void CalibrationNode::writeReport(const Report& report) const {
  const perception::Vec3 t = report.radar.transform.translation();
  const perception::Vec3 ypr = report.radar.transform.linear().eulerAngles(2, 1, 0);
  std::ofstream f = openWithParents(output_file_);
  if (!f) {
    RCLCPP_ERROR(get_logger(), "Impossible d'écrire %s", output_file_.c_str());
    return;
  }
  f << "# Généré par calibration_node : à recopier dans config/extrinsics.yaml\n"
    << "radar_link:\n"
    << "  xyz: [" << t.x() << ", " << t.y() << ", " << t.z() << "]\n"
    << "  rpy: [" << ypr(2) << ", " << ypr(1) << ", " << ypr(0) << "]\n"
    << "  rmse_m: " << report.radar.rmse << "\n"
    << "  inliers: " << report.radar.num_inliers << "\n";
  if (report.radar_time_offset) {
    f << "  # à reporter dans fusion_tracker.time_offset_radar (perception.yaml)\n"
      << "  time_offset_s: " << report.radar_time_offset->offset_s << "\n";
  }
  if (report.camera_residual_mrad) {
    f << "thermal_link:\n  angular_residual_mrad: " << *report.camera_residual_mrad << "\n";
  }
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::CalibrationNode)
