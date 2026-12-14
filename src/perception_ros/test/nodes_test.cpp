/// @file nodes_test.cpp
/// @brief Comportements des nœuds vérifiés sans DDS ni minuterie, par leurs entrées directes.
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>

#include "perception_ros/calibration_node.hpp"
#include "perception_ros/conversions.hpp"
#include "perception_ros/fusion_tracker_node.hpp"
#include "perception_ros/yolox_model.hpp"

namespace perception_ros {
namespace {

using diagnostic_msgs::msg::DiagnosticStatus;
using Fusion = FusionTrackerNode;

rclcpp::NodeOptions withParams(std::vector<rclcpp::Parameter> params = {}) {
  return rclcpp::NodeOptions().parameter_overrides(params);
}

nav_msgs::msg::Odometry odometry(double t) {
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = toStamp(t);
  msg.pose.pose.orientation.w = 1.0;
  return msg;
}

Fusion::LidarMsg::SharedPtr lidarScan(double t, const std::string& frame = "base_link",
                                      bool empty = false) {
  auto msg = std::make_shared<Fusion::LidarMsg>();
  msg->header.stamp = toStamp(t);
  msg->header.frame_id = frame;
  if (!empty) {
    perception_msgs::msg::Detection3D d;
    d.centroid.x = 20.0;
    d.covariance = {0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01};
    msg->detections.push_back(d);
  }
  return msg;
}

/// Fait tourner la fusion à 10 Hz sur [from, to], et renvoie la dernière publication.
std::optional<perception_msgs::msg::TrackArray> run(Fusion& fusion, int from, int to,
                                                    bool with_lidar = true) {
  std::optional<perception_msgs::msg::TrackArray> out;
  for (int k = from; k <= to; ++k) {
    const double t = 0.1 * k;
    fusion.addOdometry(odometry(t));
    if (with_lidar) fusion.addLidar(lidarScan(t));
    out = fusion.step(t + 0.2);
  }
  return out;
}

unsigned char levelOf(Fusion& fusion, double now, const std::string& name) {
  for (const auto& status : fusion.diagnostics(now).status) {
    if (status.name == name) return status.level;
  }
  return 255;
}

TEST(FusionNode, TracksDisappearAndSensorTurnsStaleWhenItGoesSilent) {
  auto fusion = std::make_shared<Fusion>(withParams());
  const auto alive = run(*fusion, 10, 20);
  ASSERT_TRUE(alive);
  ASSERT_EQ(alive->tracks.size(), 1u);
  EXPECT_EQ(levelOf(*fusion, 2.2, "fusion: lidar"), DiagnosticStatus::OK);
  EXPECT_EQ(levelOf(*fusion, 2.2, "fusion: radar"), DiagnosticStatus::WARN);  // jamais vu

  const auto silent = run(*fusion, 21, 80, false);
  ASSERT_TRUE(silent);
  EXPECT_TRUE(silent->tracks.empty());
  EXPECT_EQ(levelOf(*fusion, 8.2, "fusion: lidar"), DiagnosticStatus::STALE);
}

TEST(FusionNode, RestartsAfterABackwardsClockJump) {
  auto fusion = std::make_shared<Fusion>(withParams());
  run(*fusion, 1000, 1010);
  const auto after = run(*fusion, 10, 20);
  ASSERT_TRUE(after);
  ASSERT_EQ(after->tracks.size(), 1u);
  EXPECT_LT(toSeconds(after->header.stamp), 3.0);
}

TEST(FusionNode, ScanWithoutExtrinsicDoesNotPenaliseTracks) {
  auto fusion = std::make_shared<Fusion>(withParams());
  const auto before = run(*fusion, 10, 20);
  ASSERT_EQ(before->tracks.size(), 1u);
  fusion->addOdometry(odometry(2.1));
  fusion->addLidar(lidarScan(2.1, "unknown_link"));
  const auto after = fusion->step(2.3);
  ASSERT_EQ(after->tracks.size(), 1u);
  EXPECT_FLOAT_EQ(after->tracks[0].existence, before->tracks[0].existence);
}

TEST(FusionNode, AppliesTheSensorTimeOffset) {
  auto fusion = std::make_shared<Fusion>(withParams({{"time_offset_lidar", 0.05}}));
  const auto out = run(*fusion, 10, 20);
  ASSERT_TRUE(out);
  EXPECT_NEAR(toSeconds(out->header.stamp), 1.95, 1e-6);
}

TEST(FusionNode, RadarDopplerAccountsForTheCarrierRotation) {
  // Radar 2 m devant le centre d'un porteur qui tourne : une cible fixe, placée sur le côté, a une
  // vitesse radiale égale à -ω × bras de levier. Compensée, elle ne doit pas passer pour mobile.
  auto fusion = std::make_shared<Fusion>(withParams({{"min_moving_hits", 3}, {"confirm_hits", 3}}));
  perception::Pose mount = perception::Pose::Identity();
  mount.translation() = perception::Vec3(2, 0, 0);
  fusion->extrinsics().set("radar_link", mount);
  constexpr double kRate = 1.0;
  std::optional<perception_msgs::msg::TrackArray> out;
  for (int k = 0; k <= 8; ++k) {
    const double t = 1.0 + 0.05 * k;
    const double yaw = kRate * (t - 1.0);
    auto odom = odometry(t);
    odom.pose.pose.orientation.z = std::sin(yaw / 2);
    odom.pose.pose.orientation.w = std::cos(yaw / 2);
    fusion->addOdometry(odom);
    for (int i = 0; i < 10; ++i) {
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = toStamp(t - 0.045 + 0.005 * i);
      imu.angular_velocity.z = kRate;
      fusion->addImu(imu);
    }
    // Cible fixe en (2, 20) monde, vue du radar.
    const perception::Vec3 radar(2 * std::cos(yaw), 2 * std::sin(yaw), 0);
    const perception::Vec3 sight = perception::Vec3(2, 20, 0) - radar;
    const perception::Vec3 velocity(-2 * kRate * std::sin(yaw), 2 * kRate * std::cos(yaw), 0);
    auto scan = std::make_shared<Fusion::RadarMsg>();
    scan->header.stamp = toStamp(t);
    scan->header.frame_id = "radar_link";
    scan->sigma_range = 0.3;
    scan->sigma_azimuth = 0.01;
    scan->sigma_elevation = 0.02;
    scan->sigma_range_rate = 0.1;
    perception_msgs::msg::RadarDetection d;
    d.range = sight.norm();
    d.azimuth = std::remainder(std::atan2(sight.y(), sight.x()) - yaw, 2 * M_PI);
    d.range_rate = -velocity.dot(sight.normalized());
    scan->detections.push_back(d);
    fusion->addRadar(scan);
    out = fusion->step(t + 0.16);
  }
  ASSERT_TRUE(out);
  EXPECT_TRUE(out->tracks.empty());
}

TEST(CalibrationNode, WritesWhereTheContainerMountsResults) {
  auto node = std::make_shared<CalibrationNode>(withParams());
  const auto path = node->get_parameter("output_file").as_string();
  EXPECT_EQ(path.rfind("/tmp/results/", 0), 0u) << path;

  const auto dir = std::filesystem::temp_directory_path() / "msf_calibration_test";
  std::filesystem::remove_all(dir);
  EXPECT_TRUE(openWithParents((dir / "a" / "result.yaml").string()).good());
  std::filesystem::remove_all(dir);
}

TEST(YoloxModel, ChecksShapeAndMatchesVehicleClasses) {
  EXPECT_EQ(yoloxClasses({1, 3549, 85}, 416), 80);
  EXPECT_EQ(yoloxClasses({1, 3549, 7}, 416), 2);
  EXPECT_THROW(yoloxClasses({1, 8400, 85}, 416), std::runtime_error);
  EXPECT_THROW(yoloxClasses({1, 84, 3549}, 416), std::runtime_error);

  EXPECT_TRUE(vehicleClasses(80, std::nullopt)[7]);
  EXPECT_TRUE(vehicleClasses(1, std::nullopt)[0]);
  EXPECT_THROW(vehicleClasses(2, std::nullopt), std::runtime_error);
  EXPECT_THROW(vehicleClasses(3, std::vector<std::string>{"car", "tree"}), std::runtime_error);
  EXPECT_THROW(vehicleClasses(2, std::vector<std::string>{"tree", "person"}), std::runtime_error);
  const auto two = vehicleClasses(2, std::vector<std::string>{"tree", "car"});
  EXPECT_FALSE(two[0]);
  EXPECT_TRUE(two[1]);

  const auto dir = std::filesystem::temp_directory_path();
  std::ofstream(dir / "msf_model.classes.txt") << "car\r\ntree\n\n";
  const auto names = readClassNames((dir / "msf_model.onnx").string());
  ASSERT_TRUE(names);
  EXPECT_EQ(*names, (std::vector<std::string>{"car", "tree"}));
  std::filesystem::remove(dir / "msf_model.classes.txt");
}

}  // namespace
}  // namespace perception_ros

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
