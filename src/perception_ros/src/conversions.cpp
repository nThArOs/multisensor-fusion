/// @file conversions.cpp
#include "perception_ros/conversions.hpp"

#include <algorithm>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace perception_ros {

double toSeconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

builtin_interfaces::msg::Time toStamp(double seconds) {
  const auto ns = static_cast<int64_t>(seconds * 1e9);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  stamp.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return stamp;
}

perception::Pose toPose(const geometry_msgs::msg::TransformStamped& transform) {
  return tf2::transformToEigen(transform);
}

OdometrySample toOdometrySample(const nav_msgs::msg::Odometry& odom) {
  const auto& p = odom.pose.pose;
  perception::Pose pose = perception::Pose::Identity();
  pose.linear() =
      Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
          .normalized()
          .toRotationMatrix();
  pose.translation() = perception::Vec3(p.position.x, p.position.y, p.position.z);
  // La vitesse d'une odométrie ROS est exprimée dans le repère du porteur.
  const auto& v = odom.twist.twist.linear;
  return {toSeconds(odom.header.stamp), pose, pose.linear() * perception::Vec3(v.x, v.y, v.z)};
}

perception::ImuSample toImuSample(const sensor_msgs::msg::Imu& imu) {
  perception::ImuSample s;
  s.stamp = toSeconds(imu.header.stamp);
  s.angular_velocity = {imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z};
  s.linear_acceleration = {imu.linear_acceleration.x, imu.linear_acceleration.y,
                           imu.linear_acceleration.z};
  return s;
}

void toPointCloud(const sensor_msgs::msg::PointCloud2& msg,
                  std::vector<perception::PointXYZI>& out) {
  out.resize(static_cast<std::size_t>(msg.width) * msg.height);
  const bool has_intensity =
      std::any_of(msg.fields.begin(), msg.fields.end(),
                  [](const auto& field) { return field.name == "intensity"; });

  sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  std::size_t i = 0;
  if (has_intensity) {
    sensor_msgs::PointCloud2ConstIterator<float> intensity(msg, "intensity");
    for (; x != x.end(); ++x, ++y, ++z, ++intensity) out[i++] = {*x, *y, *z, *intensity};
  } else {
    for (; x != x.end(); ++x, ++y, ++z) out[i++] = {*x, *y, *z, 0.f};
  }
  out.resize(i);
}

perception_msgs::msg::Detection3D toMsg(const perception::LidarDetection& d) {
  perception_msgs::msg::Detection3D msg;
  msg.centroid.x = d.centroid.x();
  msg.centroid.y = d.centroid.y();
  msg.centroid.z = d.centroid.z();
  msg.size.x = d.size.x();
  msg.size.y = d.size.y();
  msg.size.z = d.size.z();
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(msg.covariance.data()) = d.covariance;
  msg.num_points = d.num_points;
  msg.moving_fraction = d.moving_fraction;
  return msg;
}

perception::LidarDetection fromMsg(const perception_msgs::msg::Detection3D& msg) {
  perception::LidarDetection d;
  d.centroid = {msg.centroid.x, msg.centroid.y, msg.centroid.z};
  d.size = {msg.size.x, msg.size.y, msg.size.z};
  d.covariance =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(msg.covariance.data());
  d.num_points = msg.num_points;
  d.moving_fraction = msg.moving_fraction;
  return d;
}

perception_msgs::msg::RadarDetection toMsg(const perception::RadarDetection& d) {
  perception_msgs::msg::RadarDetection msg;
  msg.range = d.range;
  msg.azimuth = d.azimuth;
  msg.elevation = d.elevation;
  msg.range_rate = d.range_rate;
  msg.snr_db = d.snr_db;
  return msg;
}

perception::RadarDetection fromMsg(const perception_msgs::msg::RadarDetection& msg) {
  return {msg.range, msg.azimuth, msg.elevation, msg.range_rate, msg.snr_db};
}

perception_msgs::msg::Track toMsg(const perception::tracking::Track& track, double now) {
  perception_msgs::msg::Track msg;
  msg.id = static_cast<uint32_t>(track.id);
  msg.status = track.confirmed() ? perception_msgs::msg::Track::CONFIRMED
                                 : perception_msgs::msg::Track::TENTATIVE;
  msg.position.x = track.x(0);
  msg.position.y = track.x(1);
  msg.position.z = track.x(2);
  msg.velocity.x = track.x(3);
  msg.velocity.y = track.x(4);
  msg.velocity.z = track.x(5);
  Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(msg.covariance.data()) = track.P;
  msg.sensor_mask = track.sensor_mask;
  msg.existence = static_cast<float>(track.existence);
  msg.vehicle_probability = static_cast<float>(track.vehicle_probability);
  msg.hits = track.hits;
  msg.age_s = now - track.created;
  return msg;
}

}  // namespace perception_ros
