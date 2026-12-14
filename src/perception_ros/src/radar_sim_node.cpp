/// @file radar_sim_node.cpp
#include "perception_ros/radar_sim_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "perception_core/common/geometry.hpp"
#include "perception_ros/conversions.hpp"

namespace perception_ros {

RadarSimNode::RadarSimNode(const rclcpp::NodeOptions& options) : Node("radar_sim", options) {
  tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));
  radar_frame_ = declare_parameter("radar_frame", "radar_link");

  const auto names = declare_parameter("target_names", std::vector<std::string>{});
  const auto rcs = declare_parameter("target_rcs", std::vector<double>{});
  // L'origine d'un modèle est au sol, alors que l'écho vient de la carrosserie.
  const auto center_z = declare_parameter("target_center_z", std::vector<double>{});
  const auto radius = declare_parameter("target_radius", std::vector<double>{});
  for (std::size_t i = 0; i < names.size(); ++i) {
    targets_[names[i]].radius_m = i < radius.size() ? radius[i] : 0.0;
    targets_[names[i]].rcs_m2 = i < rcs.size() ? rcs[i] : 10.0;
    targets_[names[i]].center_z = i < center_z.size() ? center_z[i] : 0.0;
  }

  // Montage RÉEL du radar (vérité). La fusion utilise la TF nominale de extrinsics.yaml :
  // l'écart entre les deux est ce que le nœud de calibration doit retrouver.
  const auto xyz = declare_parameter("true_mount_xyz", std::vector<double>{});
  const auto rpy = declare_parameter("true_mount_rpy", std::vector<double>{});
  if (xyz.size() == 3 && rpy.size() == 3) {
    true_mount_ = perception::poseFromRpy(rpy[0], rpy[1], rpy[2], {xyz[0], xyz[1], xyz[2]});
  }

  // Un vrai radar reçoit aussi les échos du décor, à vitesse radiale nulle une fois compensée.
  const auto scatterers = declare_parameter("static_scatterers", std::vector<double>{});
  if (declare_parameter("static_echoes", false)) {
    for (std::size_t i = 0; i + 2 < scatterers.size(); i += 3) {
      static_echoes_.push_back({{scatterers[i], scatterers[i + 1], scatterers[i + 2]},
                                perception::Vec3::Zero(),
                                20.0,
                                0.25});
    }
  }

  simulator_ = std::make_unique<perception::radar::RadarSimulator>(
      loadRadarParams(), static_cast<unsigned>(declare_parameter("seed", 1)));

  publisher_ = create_publisher<perception_msgs::msg::RadarScan>("radar/scan", 10);
  truth_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "gt/poses", 50,
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { onGroundTruth(*msg); });
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto odom = toOdometrySample(*msg);
        ego_.addOdometry(odom.stamp, odom.world_T_base, odom.velocity_world);
        last_odom_ = odom.stamp;
      });

  // La rotation du porteur, à travers le bras de levier, contribue à la vitesse radiale mesurée.
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { ego_.addImu(toImuSample(*msg)); });

  if (declare_parameter("scene_occlusion", true)) {
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "lidar/points", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(*msg); });
  }

  const double rate = declare_parameter("rate_hz", 15.0);
  // Horloge ROS : suit le temps simulé quand use_sim_time:=true.
  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
                                [this] { onTimer(); });
}

perception::radar::RadarParams RadarSimNode::loadRadarParams() {
  perception::radar::RadarParams p;
  p.max_range = declare_parameter("max_range", p.max_range);
  p.fov_azimuth = declare_parameter("fov_azimuth", p.fov_azimuth);
  p.fov_elevation = declare_parameter("fov_elevation", p.fov_elevation);
  p.sigma_range = declare_parameter("sigma_range", p.sigma_range);
  p.sigma_azimuth = declare_parameter("sigma_azimuth", p.sigma_azimuth);
  p.sigma_elevation = declare_parameter("sigma_elevation", p.sigma_elevation);
  p.sigma_range_rate = declare_parameter("sigma_range_rate", p.sigma_range_rate);
  p.clutter_per_scan = declare_parameter("clutter_per_scan", p.clutter_per_scan);
  p.occlusion_loss_db = declare_parameter("occlusion_loss_db", p.occlusion_loss_db);
  extent_sigma_ = declare_parameter("extent_sigma_range", 0.0);
  return p;
}

void RadarSimNode::onGroundTruth(const tf2_msgs::msg::TFMessage& msg) {
  for (const auto& tf : msg.transforms) {
    const auto it = targets_.find(tf.child_frame_id);
    if (it == targets_.end()) continue;
    TargetState& s = it->second;
    const double t = toSeconds(tf.header.stamp);
    const perception::Vec3 p(tf.transform.translation.x, tf.transform.translation.y,
                             tf.transform.translation.z + s.center_z);
    const double dt = t - s.stamp;
    if (s.stamp > 0 && dt > 1e-3) {
      // Vitesse par différences finies, lissée par un filtre du premier ordre.
      const perception::Vec3 v = (p - s.position) / dt;
      s.velocity = s.has_velocity ? 0.7 * s.velocity + 0.3 * v : v;
      s.has_velocity = true;
    }
    s.stamp = t;
    s.position = p;
    last_truth_ = std::max(last_truth_, t);
  }
}

void RadarSimNode::onCloud(const sensor_msgs::msg::PointCloud2& msg) {
  const auto base_T_lidar = tf_->baseToFrame(msg.header.frame_id);
  const auto base_T_radar = radarMount();
  if (!base_T_lidar || !base_T_radar) return;
  const perception::Pose radar_T_base = base_T_radar->inverse();

  toPointCloud(msg, cloud_);
  constexpr int kBins = 360;
  std::vector<float> range(kBins, std::numeric_limits<float>::infinity());
  for (const auto& point : cloud_) {
    const perception::Vec3 base = *base_T_lidar * perception::Vec3(point.x, point.y, point.z);
    // Au-dessus du sol et des bordures, sous ce qui passe par-dessus le faisceau radar ; au-delà
    // de 2 m pour ignorer le porteur.
    if (base.z() < 0.6 || base.z() > 3.0 || base.head<2>().norm() < 2.0) continue;
    const perception::Vec3 p = radar_T_base * base;
    const int bin = static_cast<int>((std::atan2(p.y(), p.x()) + M_PI) / (2.0 * M_PI) * kBins);
    float& nearest = range[std::clamp(bin, 0, kBins - 1)];
    nearest = std::min(nearest, static_cast<float>(p.head<2>().norm()));
  }
  simulator_->setSceneRange(std::move(range));
}

std::optional<perception::Pose> RadarSimNode::radarMount() {
  return true_mount_ ? true_mount_ : tf_->baseToFrame(radar_frame_);
}

void RadarSimNode::onTimer() {
  // Instant de mesure : le plus récent couvert à la fois par la vérité et l'odométrie.
  const double t = std::min(last_truth_, last_odom_);
  const auto world_T_base = ego_.poseAt(t);
  const auto base_T_radar = radarMount();
  if (t <= 0 || !world_T_base || !base_T_radar) return;
  const auto radar_velocity = ego_.sensorVelocityAt(t, *base_T_radar);
  if (!radar_velocity) return;

  std::vector<perception::radar::SimTarget> targets = static_echoes_;
  for (const auto& [name, s] : targets_) {
    if (s.stamp <= 0) continue;
    targets.push_back({s.position + s.velocity * (t - s.stamp), s.velocity, s.rcs_m2, s.radius_m});
  }

  const auto& p = simulator_->params();
  perception_msgs::msg::RadarScan out;
  out.header.stamp = toStamp(t);
  out.header.frame_id = radar_frame_;
  // L'incertitude annoncée couvre aussi la position du point de réflexion sur la carrosserie.
  out.sigma_range = std::hypot(p.sigma_range, extent_sigma_);
  out.sigma_azimuth = p.sigma_azimuth;
  out.sigma_elevation = p.sigma_elevation;
  out.sigma_range_rate = p.sigma_range_rate;
  for (const auto& d : simulator_->scan(*world_T_base * *base_T_radar, *radar_velocity, targets)) {
    out.detections.push_back(toMsg(d));
  }
  publisher_->publish(out);
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::RadarSimNode)
