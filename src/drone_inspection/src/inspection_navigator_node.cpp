/// @file inspection_navigator_node.cpp
#include "drone_inspection/inspection_navigator_node.hpp"

#include <cstdio>
#include <fstream>
#include <rclcpp/create_timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "perception_core/common/geometry.hpp"

namespace drone_inspection {

using perception::Pose;
using perception::Vec3;

InspectionNavigatorNode::InspectionNavigatorNode(const rclcpp::NodeOptions& options)
    : Node("inspection_navigator", options) {
  world_frame_ = declare_parameter("world_frame", "odom");
  report_file_ = declare_parameter("report_file", "/tmp/inspection_report.yaml");
  extrinsics_ =
      std::make_unique<ExtrinsicsCache>(*this, declare_parameter("base_frame", "base_link"));

  // --- Mission -----------------------------------------------------------------------
  const auto center = declare_parameter("structure_center", std::vector<double>{20.0, 0.0});
  structure_center_ = Vec3(center.at(0), center.at(1), 0.0);
  orbit_radius_ = declare_parameter("orbit_radius", 11.0);
  altitudes_ = declare_parameter("orbit_altitudes", std::vector<double>{4.0, 8.0});
  points_per_orbit_ = static_cast<int>(declare_parameter("points_per_orbit", 8));
  hold_s_ = declare_parameter("waypoint_hold", 1.0);
  waypoint_timeout_s_ = declare_parameter("waypoint_timeout", waypoint_timeout_s_);

  perception::planning::WatchdogParams wd;
  wd.odometry_timeout_s = declare_parameter("odometry_timeout", wd.odometry_timeout_s);
  wd.lidar_timeout_s = declare_parameter("lidar_timeout", wd.lidar_timeout_s);
  wd.land_delay_s = declare_parameter("failsafe_land_delay", wd.land_delay_s);
  watchdog_ = perception::planning::SensorWatchdog(wd);

  // --- Carte et planification ---------------------------------------------------------
  perception::mapping::VoxelMapParams mp;
  mp.resolution = declare_parameter("map_resolution", mp.resolution);
  mp.max_range = declare_parameter("map_max_range", mp.max_range);
  mp.inflation_radius = declare_parameter("safety_radius", mp.inflation_radius);
  map_ = std::make_unique<perception::mapping::VoxelMap>(mp);
  perception::planning::LocalPlannerParams pp;
  pp.max_speed = declare_parameter("max_speed", pp.max_speed);
  pp.horizon = declare_parameter("planning_horizon", pp.horizon);
  planner_ = std::make_unique<perception::planning::LocalPlanner>(pp);
  perception::inspection::AnomalyMapperParams ap;
  ap.confirm_observations = static_cast<int>(declare_parameter("anomaly_confirm_views", 3));
  ap.max_incidence_deg = declare_parameter("anomaly_max_incidence_deg", ap.max_incidence_deg);
  anomalies_ = perception::inspection::AnomalyMapper(ap);

  // --- Entrées / sorties --------------------------------------------------------------
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("drone/cmd_vel", 10);
  cmd_yaw_pub_ = create_publisher<std_msgs::msg::Float64>("drone/cmd_yaw", 10);
  land_pub_ = create_publisher<std_msgs::msg::Empty>("drone/land", 10);
  map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("inspection/map", 1);
  markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("inspection/markers", 1);

  const auto sensor_qos = rclcpp::SensorDataQoS();
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "drone/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdometry(*m); });
  lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "drone/lidar/points", sensor_qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onLidar(*m); });
  radar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "drone/radar/points", sensor_qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onRadar(*m); });
  hotspot_sub_ = create_subscription<perception_msgs::msg::BearingArray>(
      "thermal/detections", sensor_qos,
      [this](perception_msgs::msg::BearingArray::ConstSharedPtr m) { onHotspots(*m); });

  control_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.1),
                                        [this] { onControlTimer(); });
  viz_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0),
                                    [this] { publishVisualization(); });
}

void InspectionNavigatorNode::onOdometry(const nav_msgs::msg::Odometry& msg) {
  const auto& p = msg.pose.pose;
  const auto& v = msg.twist.twist.linear;
  const Eigen::Vector4d q(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
  // Une odométrie invalide ne compte pas : le chien de garde la traitera comme absente.
  if (!q.allFinite() || q.norm() < 0.5 ||
      !Vec3(p.position.x, p.position.y, p.position.z).allFinite() ||
      !Vec3(v.x, v.y, v.z).allFinite()) {
    return;
  }
  watchdog_.feedOdometry(now().seconds());
  Pose pose = Pose::Identity();
  pose.linear() =
      Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
          .normalized()
          .toRotationMatrix();
  pose.translation() = Vec3(p.position.x, p.position.y, p.position.z);
  const Vec3 v_world = pose.linear() * Vec3(v.x, v.y, v.z);
  ego_.addOdometry(toSeconds(msg.header.stamp), pose, v_world);
  position_ = pose.translation();
  velocity_ = v_world;

  if (!mission_) {
    // La mission est construite autour du point de décollage, à la première odométrie.
    mission_ = std::make_unique<perception::planning::MissionManager>(
        perception::planning::makeOrbitInspection(*position_, structure_center_, orbit_radius_,
                                                  altitudes_, points_per_orbit_, hold_s_),
        0.6, waypoint_timeout_s_);
    mission_start_ = now().seconds();
    RCLCPP_INFO(get_logger(), "Mission d'inspection : %zu points de passage",
                mission_->waypoints().size());
  }
}

std::optional<Pose> InspectionNavigatorNode::sensorPose(const std::string& frame, double stamp) {
  const auto world_T_base = ego_.poseAt(stamp);
  const auto base_T_sensor = extrinsics_->baseToFrame(frame);
  if (!world_T_base || !base_T_sensor) return std::nullopt;
  return *world_T_base * *base_T_sensor;
}

void InspectionNavigatorNode::onLidar(const sensor_msgs::msg::PointCloud2& msg) {
  const auto world_T_lidar = sensorPose(msg.header.frame_id, toSeconds(msg.header.stamp));
  if (!world_T_lidar) return;
  std::vector<Vec3> points = readXyz(msg);
  for (auto& p : points) p = *world_T_lidar * p;
  if (points.empty()) return;  // nuage vide : lidar en panne, pas espace libre
  map_->insertScan(world_T_lidar->translation(), points);
  watchdog_.feedLidar(now().seconds());
}

void InspectionNavigatorNode::onRadar(const sensor_msgs::msg::PointCloud2& msg) {
  // Radar peu résolu : on ajoute ses retours sans « nettoyer » l'espace traversé.
  const auto world_T_radar = sensorPose(msg.header.frame_id, toSeconds(msg.header.stamp));
  if (!world_T_radar) return;
  std::vector<Vec3> points = readXyz(msg);
  for (auto& p : points) p = *world_T_radar * p;
  map_->insertHits(points, 0.5f);
}

void InspectionNavigatorNode::onHotspots(const perception_msgs::msg::BearingArray& msg) {
  const double stamp = toSeconds(msg.header.stamp);
  const auto world_T_camera = sensorPose(msg.header.frame_id, stamp);
  if (!world_T_camera) return;
  for (const auto& d : msg.detections) {
    perception::inspection::HotspotObservation obs;
    obs.stamp = stamp;
    obs.world_T_camera = *world_T_camera;
    obs.detection.azimuth = d.azimuth;
    obs.detection.elevation = d.elevation;
    obs.detection.peak_value = d.peak_value;
    anomalies_.addObservation(obs, *map_);
  }
}

void InspectionNavigatorNode::onControlTimer() {
  if (!mission_ || !position_ || mission_done_) return;
  using perception::planning::FlightHealth;
  switch (watchdog_.check(now().seconds())) {
    case FlightHealth::kWaiting:
      // Aucune consigne : le pont PX4 n'arme pas tant que le lidar n'a rien fourni.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "En attente du lidar");
      return;
    case FlightHealth::kHold:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Odométrie ou lidar périmés : vol stationnaire");
      publishVelocity(Vec3::Zero());
      return;
    case FlightHealth::kLand:
      RCLCPP_ERROR(get_logger(), "Capteurs toujours périmés : atterrissage");
      publishVelocity(Vec3::Zero());
      finishMission();
      return;
    case FlightHealth::kOk:
      break;
  }
  const auto* wp = mission_->update(*position_, now().seconds());
  if (!wp) {
    finishMission();
    return;
  }
  const auto cmd = planner_->plan(*position_, *velocity_, wp->position, *map_);
  if (cmd.blocked) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Aucune direction sûre : vol stationnaire");
  }
  publishVelocity(cmd.velocity);
  std_msgs::msg::Float64 yaw;
  yaw.data = wp->yaw;
  cmd_yaw_pub_->publish(yaw);
}

void InspectionNavigatorNode::publishVelocity(const Vec3& velocity) {
  geometry_msgs::msg::TwistStamped twist;
  twist.header.stamp = now();
  twist.header.frame_id = world_frame_;
  twist.twist.linear.x = velocity.x();
  twist.twist.linear.y = velocity.y();
  twist.twist.linear.z = velocity.z();
  cmd_vel_pub_->publish(twist);
}

void InspectionNavigatorNode::finishMission() {
  mission_done_ = true;
  land_pub_->publish(std_msgs::msg::Empty());
  const auto confirmed = anomalies_.confirmed();
  const bool completed = mission_->completed();
  RCLCPP_INFO(get_logger(), "Mission %s en %.0f s : %zu défaut(s) thermique(s) confirmé(s)",
              completed ? "terminée" : "incomplète", now().seconds() - mission_start_,
              confirmed.size());

  std::ofstream f(report_file_);
  f << "# Rapport d'inspection généré par inspection_navigator\n"
    << "completed: " << (completed ? "true" : "false") << "\n"
    << "skipped_waypoints: " << mission_->skipped() << "\n"
    << "duration_s: " << now().seconds() - mission_start_ << "\n"
    << "occupied_voxels: " << map_->numOccupied() << "\n"
    << "anomalies:\n";
  for (const auto& a : confirmed) {
    f << "  - id: " << a.id << "\n"
      << "    position_m: [" << a.position.x() << ", " << a.position.y() << ", " << a.position.z()
      << "]\n"
      << "    peak_temperature_k: " << a.peak_value << "\n"
      << "    views: " << a.observations << "\n";
    RCLCPP_INFO(get_logger(), "  défaut #%d en (%.2f, %.2f, %.2f) m, %.0f K, %d vues", a.id,
                a.position.x(), a.position.y(), a.position.z(), a.peak_value, a.observations);
  }
}

void InspectionNavigatorNode::publishVisualization() {
  const auto stamp = now();
  map_pub_->publish(makeXyzCloud(map_->occupiedCenters(), world_frame_, stamp));

  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray markers;
  if (mission_) {
    Marker path;
    path.header.frame_id = world_frame_;
    path.header.stamp = stamp;
    path.ns = "mission";
    path.type = Marker::LINE_STRIP;
    path.scale.x = 0.08;
    path.color.r = 0.3f;
    path.color.g = 0.6f;
    path.color.b = 1.0f;
    path.color.a = 0.8f;
    path.pose.orientation.w = 1.0;
    for (const auto& wp : mission_->waypoints()) {
      geometry_msgs::msg::Point p;
      p.x = wp.position.x();
      p.y = wp.position.y();
      p.z = wp.position.z();
      path.points.push_back(p);
    }
    markers.markers.push_back(path);
  }
  for (const auto& a : anomalies_.anomalies()) {
    Marker m;
    m.header.frame_id = world_frame_;
    m.header.stamp = stamp;
    m.ns = "anomalies";
    m.id = a.id;
    m.type = Marker::SPHERE;
    m.pose.position.x = a.position.x();
    m.pose.position.y = a.position.y();
    m.pose.position.z = a.position.z();
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = a.confirmed ? 0.6 : 0.3;
    m.color.r = 1.0f;
    m.color.g = a.confirmed ? 0.1f : 0.7f;
    m.color.a = a.confirmed ? 0.95f : 0.5f;
    markers.markers.push_back(m);
  }
  markers_pub_->publish(markers);
}

}  // namespace drone_inspection

RCLCPP_COMPONENTS_REGISTER_NODE(drone_inspection::InspectionNavigatorNode)
