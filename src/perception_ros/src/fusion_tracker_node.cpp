/// @file fusion_tracker_node.cpp
#include "perception_ros/fusion_tracker_node.hpp"

#include <cstdio>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "perception_ros/conversions.hpp"
#include "perception_ros/sensor_ids.hpp"

namespace perception_ros {

using perception::tracking::Measurement;

FusionTrackerNode::FusionTrackerNode(const rclcpp::NodeOptions& options)
    : Node("fusion_tracker", options),
      reorder_(declare_parameter("latency_window", 0.15)),
      ego_(declare_parameter("max_extrapolation", 0.25)) {
  world_frame_ = declare_parameter("world_frame", "odom");
  lidar_min_sigma_ = declare_parameter("lidar_min_sigma", 0.1);
  tracker_ = perception::tracking::MultiTargetTracker(loadTrackerParams());
  tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));

  tracks_publisher_ = create_publisher<perception_msgs::msg::TrackArray>("fusion/tracks", 10);
  markers_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("fusion/markers", 10);

  const auto qos = rclcpp::SensorDataQoS();
  lidar_subscription_ = create_subscription<LidarMsg>(
      "lidar/detections", qos,
      [this](LidarMsg::ConstSharedPtr m) { enqueue(toSeconds(m->header.stamp), m); });
  radar_subscription_ = create_subscription<RadarMsg>(
      "radar/scan", qos,
      [this](RadarMsg::ConstSharedPtr m) { enqueue(toSeconds(m->header.stamp), m); });
  thermal_subscription_ = create_subscription<ThermalMsg>(
      "thermal/detections", qos,
      [this](ThermalMsg::ConstSharedPtr m) { enqueue(toSeconds(m->header.stamp), m); });
  // IMU supposée alignée sur base_link (sinon, la tourner avec son extrinsèque).
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { ego_.addImu(toImuSample(*m)); });
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const auto odom = toOdometrySample(*m);
        ego_.addOdometry(odom.stamp, odom.world_T_base, odom.velocity_world);
      });

  const double rate = declare_parameter("publish_rate", 30.0);
  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
                                [this] { step(); });
}

perception::tracking::TrackerParams FusionTrackerNode::loadTrackerParams() {
  perception::tracking::TrackerParams p;
  p.accel_sigma_xy = declare_parameter("accel_noise_xy", p.accel_sigma_xy);
  p.accel_sigma_z = declare_parameter("accel_noise_z", p.accel_sigma_z);
  p.gate_probability = declare_parameter("gate_probability", p.gate_probability);
  p.lifecycle.confirm_hits = static_cast<int>(declare_parameter("confirm_hits", 4));
  p.lifecycle.tentative_timeout_s =
      declare_parameter("tentative_timeout", p.lifecycle.tentative_timeout_s);
  p.lifecycle.max_coast_s = declare_parameter("max_coast", p.lifecycle.max_coast_s);
  return p;
}

void FusionTrackerNode::enqueue(double stamp, Scan scan) {
  if (!reorder_.push(stamp, std::move(scan))) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Scan arrivé trop tard, ignoré (%zu au total) : augmenter "
                         "latency_window ?",
                         reorder_.dropped());
  }
}

void FusionTrackerNode::step() {
  for (auto& [stamp, scan] : reorder_.popReady(get_clock()->now().seconds())) {
    const auto world_T_base = ego_.poseAt(stamp);
    const auto ego_velocity = ego_.velocityAt(stamp);
    if (!world_T_base || !ego_velocity) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Pose du porteur inconnue à t = %.3f s (odométrie en retard ?)", stamp);
      continue;
    }
    const ScanContext ctx{stamp, *world_T_base, *ego_velocity};
    // Visiteur : chaque type de message a sa conversion en mesures monde.
    const auto measurements =
        std::visit([&](const auto& msg) { return toMeasurements(*msg, ctx); }, scan);
    tracker_.processScan(stamp, measurements);
  }
  publish();
}

std::vector<Measurement> FusionTrackerNode::toMeasurements(const LidarMsg& msg,
                                                           const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_frame = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_frame) return out;
  const perception::Pose world_T_frame = ctx.world_T_base * *base_T_frame;
  const perception::Mat3 r = world_T_frame.linear();
  const perception::Mat3 floor = perception::Mat3::Identity() * lidar_min_sigma_ * lidar_min_sigma_;

  for (const auto& d : msg.detections) {
    const auto det = fromMsg(d);
    perception::tracking::CartesianMeasurement m;
    m.position = world_T_frame * det.centroid;
    m.covariance = r * det.covariance * r.transpose() + floor;
    out.push_back({ctx.stamp, kLidar, m});
  }
  return out;
}

std::vector<Measurement> FusionTrackerNode::toMeasurements(const RadarMsg& msg,
                                                           const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_radar = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_radar) return out;

  perception::tracking::RadarMeasurement m;
  m.sensor = {ctx.world_T_base * *base_T_radar, ctx.ego_velocity};  // bras de levier négligé
  m.sigma_range = msg.sigma_range;
  m.sigma_azimuth = msg.sigma_azimuth;
  m.sigma_elevation = msg.sigma_elevation;
  m.sigma_range_rate = msg.sigma_range_rate;
  for (const auto& d : msg.detections) {
    m.detection = fromMsg(d);
    out.push_back({ctx.stamp, kRadar, m});
  }
  return out;
}

std::vector<Measurement> FusionTrackerNode::toMeasurements(const ThermalMsg& msg,
                                                           const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_camera = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_camera) return out;

  perception::tracking::BearingMeasurement m;
  m.sensor = {ctx.world_T_base * *base_T_camera, ctx.ego_velocity};
  m.sigma_azimuth = std::max(msg.sigma_azimuth, 1e-4);
  m.sigma_elevation = std::max(msg.sigma_elevation, 1e-4);
  for (const auto& d : msg.detections) {
    m.detection.azimuth = d.azimuth;
    m.detection.elevation = d.elevation;
    out.push_back({ctx.stamp, kThermal, m});
  }
  return out;
}

void FusionTrackerNode::publish() {
  // Pistes rapportées à l'instant de la dernière mesure traitée (pas d'extrapolation).
  const double t = tracker_.lastStamp();
  if (t <= 0) return;
  const auto tracks = tracker_.tracksAt(t);

  perception_msgs::msg::TrackArray msg;
  msg.header.stamp = toStamp(t);
  msg.header.frame_id = world_frame_;
  for (const auto& track : tracks) msg.tracks.push_back(toMsg(track, t));
  tracks_publisher_->publish(msg);
  markers_publisher_->publish(makeMarkers(tracks, msg.header));
}

visualization_msgs::msg::MarkerArray FusionTrackerNode::makeMarkers(
    const std::vector<perception::tracking::Track>& tracks,
    const std_msgs::msg::Header& header) const {
  using visualization_msgs::msg::Marker;
  constexpr std::uint32_t kAllSensors = (1u << kLidar) | (1u << kRadar) | (1u << kThermal);

  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);

  for (const auto& track : tracks) {
    Marker sphere;
    sphere.header = header;
    sphere.ns = "tracks";
    sphere.id = track.id;
    sphere.type = Marker::SPHERE;
    sphere.pose.position.x = track.x(0);
    sphere.pose.position.y = track.x(1);
    sphere.pose.position.z = track.x(2);
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 1.5;
    // Vert : piste vue par les trois capteurs ; jaune sinon.
    const bool fused = (track.sensor_mask & kAllSensors) == kAllSensors;
    sphere.color.r = fused ? 0.1f : 1.0f;
    sphere.color.g = 0.8f;
    sphere.color.b = 0.2f;
    sphere.color.a = 0.8f;
    markers.markers.push_back(sphere);

    Marker label = sphere;
    label.ns = "labels";
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose.position.z += 2.0;
    label.scale.x = label.scale.y = 0.0;
    label.scale.z = 1.0;
    label.color.r = label.color.g = label.color.b = 1.0f;
    char text[48];
    std::snprintf(text, sizeof(text), "#%d  %.1f m/s", track.id, track.velocity().norm());
    label.text = text;
    markers.markers.push_back(label);
  }
  return markers;
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::FusionTrackerNode)
