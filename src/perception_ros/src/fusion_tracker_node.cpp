/// @file fusion_tracker_node.cpp
#include "perception_ros/fusion_tracker_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <utility>

#include "perception_ros/conversions.hpp"
#include "perception_ros/diagnostics.hpp"
#include "perception_ros/sensor_ids.hpp"

namespace perception_ros {

using perception::tracking::Measurement;

namespace {

constexpr std::array<const char*, 4> kSensorNames{"lidar", "radar", "thermal", "camera"};

/// Met en tête les mesures à garder si le pisteur doit délester : les plus proches du porteur,
/// ou, pour les directions seules, les mieux notées par le classifieur.
void sortByPriority(std::vector<Measurement>& measurements, const perception::Vec3& carrier) {
  using namespace perception::tracking;
  const auto key = [&carrier](const Measurement& m) {
    if (const auto* c = std::get_if<CartesianMeasurement>(&m.data)) {
      return (c->position - carrier).norm();
    }
    if (const auto* r = std::get_if<RadarMeasurement>(&m.data)) return r->detection.range;
    return -std::get<BearingMeasurement>(m.data).vehicle_score;
  };
  std::stable_sort(measurements.begin(), measurements.end(),
                   [&](const Measurement& a, const Measurement& b) { return key(a) < key(b); });
}

}  // namespace

FusionTrackerNode::FusionTrackerNode(const rclcpp::NodeOptions& options)
    : Node("fusion_tracker", options),
      latency_window_s_(declare_parameter("latency_window", 0.15)),
      reorder_(latency_window_s_, declare_parameter("max_future_stamp", 1.0)),
      ego_(declare_parameter("max_extrapolation", 0.25)) {
  world_frame_ = declare_parameter("world_frame", "odom");
  lidar_min_sigma_ = declare_parameter("lidar_min_sigma", 0.1);
  sensor_timeout_s_ = declare_parameter("sensor_timeout", 1.0);
  for (std::size_t i = 0; i < kSensorNames.size(); ++i) {
    time_offset_s_[i] = declare_parameter(std::string("time_offset_") + kSensorNames[i], 0.0);
  }
  tracker_ = perception::tracking::MultiTargetTracker(loadTrackerParams());
  tf_ = std::make_unique<StaticTfCache>(*this, declare_parameter("base_frame", "base_link"));

  tracks_publisher_ = create_publisher<perception_msgs::msg::TrackArray>("fusion/tracks", 10);
  markers_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("fusion/markers", 10);
  diagnostics_publisher_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

  // Liste des capteurs fusionnés : permet de mesurer l'apport de chacun.
  const auto sensors =
      declare_parameter("sensors", std::vector<std::string>{"lidar", "radar", "thermal", "camera"});
  const auto enabled = [&sensors](const char* name) {
    return std::find(sensors.begin(), sensors.end(), name) != sensors.end();
  };
  use_lidar_ = enabled("lidar");
  use_radar_ = enabled("radar");
  use_thermal_ = enabled("thermal");
  use_camera_ = enabled("camera");
  const auto qos = rclcpp::SensorDataQoS();
  lidar_subscription_ = create_subscription<LidarMsg>(
      "lidar/detections", qos, [this](LidarMsg::ConstSharedPtr m) { addLidar(m); });
  radar_subscription_ = create_subscription<RadarMsg>(
      "radar/scan", qos, [this](RadarMsg::ConstSharedPtr m) { addRadar(m); });
  camera_subscription_ = create_subscription<ThermalMsg>(
      "turret/detections", qos, [this](ThermalMsg::ConstSharedPtr m) { addCamera(m); });
  thermal_subscription_ = create_subscription<ThermalMsg>(
      "thermal/detections", qos, [this](ThermalMsg::ConstSharedPtr m) { addThermal(m); });
  // IMU supposée alignée sur base_link (sinon, la tourner avec son extrinsèque).
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { addImu(*m); });
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { addOdometry(*m); });

  const double rate = declare_parameter("publish_rate", 30.0);
  timer_ =
      rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this] {
        const double now = get_clock()->now().seconds();
        if (const auto msg = step(now)) {
          tracks_publisher_->publish(*msg);
          markers_publisher_->publish(
              makeMarkers(tracker_.tracksAt(tracker_.lastStamp()), msg->header));
        }
        if (now - last_diagnostics_ >= 1.0 || now < last_diagnostics_) {
          last_diagnostics_ = now;
          diagnostics_publisher_->publish(diagnostics(now));
        }
      });
}

void FusionTrackerNode::addLidar(LidarMsg::ConstSharedPtr msg) {
  if (use_lidar_) enqueue(msg->header, kLidar, msg);
}

void FusionTrackerNode::addRadar(RadarMsg::ConstSharedPtr msg) {
  if (use_radar_) enqueue(msg->header, kRadar, msg);
}

void FusionTrackerNode::addThermal(ThermalMsg::ConstSharedPtr msg) {
  if (use_thermal_) enqueue(msg->header, kThermal, msg);
}

void FusionTrackerNode::addCamera(ThermalMsg::ConstSharedPtr msg) {
  if (use_camera_) enqueue(msg->header, kCamera, msg);
}

void FusionTrackerNode::addImu(const sensor_msgs::msg::Imu& msg) {
  ego_.addImu(toImuSample(msg));
  imu_received_ = true;
}

void FusionTrackerNode::addOdometry(const nav_msgs::msg::Odometry& msg) {
  const auto odom = toOdometrySample(msg);
  ego_.addOdometry(odom.stamp, odom.world_T_base, odom.velocity_world);
  odom_received_ = true;
}

perception::tracking::TrackerParams FusionTrackerNode::loadTrackerParams() {
  perception::tracking::TrackerParams p;
  p.accel_sigma_xy = declare_parameter("accel_noise_xy", p.accel_sigma_xy);
  p.accel_sigma_z = declare_parameter("accel_noise_z", p.accel_sigma_z);
  p.gate_probability = declare_parameter("gate_probability", p.gate_probability);
  p.min_moving_hits = static_cast<int>(declare_parameter("min_moving_hits", p.min_moving_hits));
  p.min_radial_speed = declare_parameter("min_radial_speed", p.min_radial_speed);
  p.min_existence = declare_parameter("min_existence", p.min_existence);
  p.min_moving_fraction = declare_parameter("min_moving_fraction", p.min_moving_fraction);
  p.class_period_s = declare_parameter("class_period", p.class_period_s);
  p.motion_timeout_s = declare_parameter("motion_timeout", p.motion_timeout_s);
  p.lifecycle.confirm_hits = static_cast<int>(declare_parameter("confirm_hits", 4));
  p.lifecycle.tentative_timeout_s =
      declare_parameter("tentative_timeout", p.lifecycle.tentative_timeout_s);
  p.lifecycle.max_coast_s = declare_parameter("max_coast", p.lifecycle.max_coast_s);
  p.max_tracks =
      static_cast<std::size_t>(declare_parameter("max_tracks", static_cast<int>(p.max_tracks)));
  p.max_measurements = static_cast<std::size_t>(
      declare_parameter("max_measurements", static_cast<int>(p.max_measurements)));
  return p;
}

void FusionTrackerNode::enqueue(const std_msgs::msg::Header& header, int sensor, Scan scan) {
  if (!reorder_.push(toSeconds(header.stamp) - time_offset_s_[sensor], std::move(scan))) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Scan %s ignoré : %zu trop tard (augmenter latency_window ?), %zu datés "
                         "du futur (horloge du capteur ?)",
                         kSensorNames[sensor], reorder_.dropped(), reorder_.rejectedFuture());
  }
}

std::optional<perception_msgs::msg::TrackArray> FusionTrackerNode::step(double now) {
  const bool clock_reset = reorder_.observeClock(now);
  if (clock_reset) {
    RCLCPP_WARN(get_logger(), "Recul de l'horloge : pistage remis à zéro");
    tracker_.reset();
    for (auto& monitor : monitors_) monitor.reset();
    odom_monitor_.reset();
    imu_monitor_.reset();
  }
  if (std::exchange(odom_received_, false)) odom_monitor_.markUsed(now);
  if (std::exchange(imu_received_, false)) imu_monitor_.markUsed(now);

  for (auto& [stamp, scan] : reorder_.popReady(now)) {
    const auto world_T_base = ego_.poseAt(stamp);
    const auto ego_velocity = ego_.velocityAt(stamp);
    if (!world_T_base || !ego_velocity) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Pose du porteur inconnue à t = %.3f s (odométrie en retard ?)", stamp);
      continue;
    }
    const ScanContext ctx{stamp, *world_T_base, *ego_velocity};
    // Visiteur : chaque type de message a sa conversion en mesures monde.
    auto measurements =
        std::visit([&](const auto& msg) { return toMeasurements(*msg, ctx); }, scan);
    if (!measurements) continue;
    if (measurements->size() > tracker_.params().max_measurements) {
      sortByPriority(*measurements, ctx.world_T_base.translation());
    }
    const auto coverage = coverageOf(scan, ctx);
    tracker_.processScan(stamp, *measurements, &coverage);
    // Un scan très en retard sur l'horloge du nœud ne prouve pas que le capteur est vivant.
    if (now - stamp <= sensor_timeout_s_) {
      int sensor = kLidar;
      if (std::holds_alternative<RadarMsg::ConstSharedPtr>(scan)) sensor = kRadar;
      if (const auto* bearing = std::get_if<ThermalMsg::ConstSharedPtr>(&scan)) {
        sensor = (*bearing)->header.frame_id == "turret_base" ? kCamera : kThermal;
      }
      monitors_[sensor].markUsed(now);
    }
  }
  // Périme les pistes même sans aucun scan. La fenêtre de latence est retranchée : les scans
  // encore en attente peuvent les prolonger.
  tracker_.prune(now - latency_window_s_);
  // Pistes rapportées à l'instant de la dernière mesure traitée (pas d'extrapolation).
  const double t = tracker_.lastStamp();
  // Après une remise à zéro, un tableau vide efface les pistes mémorisées par les abonnés.
  if (t <= 0 && !clock_reset) return std::nullopt;
  perception_msgs::msg::TrackArray msg;
  msg.header.stamp = toStamp(t > 0 ? t : now);
  msg.header.frame_id = world_frame_;
  for (const auto& track : tracker_.tracksAt(t)) msg.tracks.push_back(toMsg(track, t));
  return msg;
}

diagnostic_msgs::msg::DiagnosticArray FusionTrackerNode::diagnostics(double now) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  diagnostic_msgs::msg::DiagnosticArray out;
  out.header.stamp = toStamp(now);
  const auto add = [&](const std::string& name, const perception::sync::SensorMonitor& monitor) {
    using perception::sync::SensorHealth;
    const auto health = monitor.health(now, sensor_timeout_s_);
    auto status = makeStatus("fusion: " + name,
                             health == SensorHealth::Ok      ? DiagnosticStatus::OK
                             : health == SensorHealth::Stale ? DiagnosticStatus::STALE
                                                             : DiagnosticStatus::WARN,
                             health == SensorHealth::Ok      ? "ok"
                             : health == SensorHealth::Stale ? "stale"
                                                             : "absent");
    status.values.resize(1);
    status.values[0].key = "age_s";
    status.values[0].value = std::to_string(monitor.age(now));
    out.status.push_back(status);
  };
  const std::array<bool, 4> enabled{use_lidar_, use_radar_, use_thermal_, use_camera_};
  for (std::size_t i = 0; i < kSensorNames.size(); ++i) {
    if (enabled[i]) add(kSensorNames[i], monitors_[i]);
  }
  add("odom", odom_monitor_);
  add("imu", imu_monitor_);

  const std::size_t shed =
      tracker_.shedMeasurements() + tracker_.shedTracks() + reorder_.overflowed();
  auto status = makeStatus("fusion: pisteur",
                           shed > reported_shed_ ? DiagnosticStatus::WARN : DiagnosticStatus::OK,
                           shed > reported_shed_ ? "délestage en cours" : "ok");
  reported_shed_ = shed;
  const std::array<std::pair<const char*, std::size_t>, 5> counters{
      {{"shed_measurements", tracker_.shedMeasurements()},
       {"shed_tracks", tracker_.shedTracks()},
       {"late_scans", reorder_.dropped()},
       {"future_scans", reorder_.rejectedFuture()},
       {"overflowed_scans", reorder_.overflowed()}}};
  for (const auto& [key, value] : counters) {
    status.values.emplace_back();
    status.values.back().key = key;
    status.values.back().value = std::to_string(value);
  }
  out.status.push_back(status);
  return out;
}

FusionTrackerNode::Measurements FusionTrackerNode::toMeasurements(const LidarMsg& msg,
                                                                  const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_frame = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_frame) return std::nullopt;
  const perception::Pose world_T_frame = ctx.world_T_base * *base_T_frame;
  const perception::Mat3 r = world_T_frame.linear();
  const perception::Mat3 floor = perception::Mat3::Identity() * lidar_min_sigma_ * lidar_min_sigma_;

  for (const auto& d : msg.detections) {
    const auto det = fromMsg(d);
    perception::tracking::CartesianMeasurement m;
    m.position = world_T_frame * det.centroid;
    m.covariance = r * det.covariance * r.transpose() + floor;
    m.moving_fraction = det.moving_fraction;
    out.push_back({ctx.stamp, kLidar, m});
  }
  return out;
}

FusionTrackerNode::Measurements FusionTrackerNode::toMeasurements(const RadarMsg& msg,
                                                                  const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_radar = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_radar) return std::nullopt;

  perception::tracking::RadarMeasurement m;
  // La rotation du porteur déplace aussi le radar (bras de levier), donc fausse le Doppler.
  m.sensor = {ctx.world_T_base * *base_T_radar,
              ego_.sensorVelocityAt(ctx.stamp, *base_T_radar).value_or(ctx.ego_velocity)};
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

FusionTrackerNode::Measurements FusionTrackerNode::toMeasurements(const ThermalMsg& msg,
                                                                  const ScanContext& ctx) {
  std::vector<Measurement> out;
  const auto base_T_camera = tf_->baseToFrame(msg.header.frame_id);
  if (!base_T_camera) return std::nullopt;

  perception::tracking::BearingMeasurement m;
  m.sensor = {ctx.world_T_base * *base_T_camera, ctx.ego_velocity};
  m.sigma_azimuth = std::max(msg.sigma_azimuth, 1e-4);
  m.sigma_elevation = std::max(msg.sigma_elevation, 1e-4);
  for (const auto& d : msg.detections) {
    m.detection.azimuth = d.azimuth;
    m.detection.elevation = d.elevation;
    const bool camera = msg.header.frame_id == "turret_base";
    m.vehicle_score = camera ? d.vehicle_score : -1.0;
    out.push_back({ctx.stamp, camera ? kCamera : kThermal, m});
  }
  return out;
}

perception::tracking::Coverage FusionTrackerNode::coverageOf(const Scan& scan,
                                                             const ScanContext& ctx) {
  // Champs et probabilités de détection supposés : à remplacer par des valeurs mesurées.
  perception::tracking::Coverage c;
  double range = 60.0, axis = 0.0, half_fov = M_PI;
  if (std::holds_alternative<LidarMsg::ConstSharedPtr>(scan)) {
    c.detection_probability = 0.7;
    c.likelihood_ratio = 3.0;
  } else if (std::holds_alternative<RadarMsg::ConstSharedPtr>(scan)) {
    c.detection_probability = 0.6;
    c.likelihood_ratio = 4.0;
    range = 80.0;
    half_fov = 0.9;
  } else {
    const auto& msg = *std::get<ThermalMsg::ConstSharedPtr>(scan);
    const bool camera = msg.header.frame_id == "turret_base";
    c.detection_probability = 0.5;
    c.likelihood_ratio = camera ? 8.0 : 4.0;
    c.classifies = camera;
    c.vehicles_only = true;
    axis = camera ? msg.boresight_azimuth : 0.0;
    half_fov = camera ? 0.25 : 0.55;
    range = camera ? 35.0 : 50.0;
  }
  const perception::Pose base_T_world = ctx.world_T_base.inverse();
  c.sees = [=](const perception::Vec3& world) {
    const perception::Vec3 p = base_T_world * world;
    return p.head<2>().norm() < range &&
           std::abs(std::remainder(std::atan2(p.y(), p.x()) - axis, 2.0 * M_PI)) < half_fov;
  };
  return c;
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
    std::snprintf(text, sizeof(text), "#%d %s %.0f%% %.1f m/s", track.id,
                  track.vehicle_probability > 0.5 ? "voiture" : "objet", 100.0 * track.existence,
                  track.velocity().norm());
    label.text = text;
    markers.markers.push_back(label);
  }
  return markers;
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::FusionTrackerNode)
