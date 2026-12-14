/// @file inspection_test.cpp
/// @brief Tests de la géolocalisation des points chauds.
#include <gtest/gtest.h>

#include <limits>

#include "perception_core/common/geometry.hpp"
#include "perception_core/inspection/anomaly_mapper.hpp"
#include "perception_core/inspection/px4_odometry.hpp"

using namespace perception;
using namespace perception::inspection;

namespace {

/// Mur x = 12 balayé par un lidar depuis deux positions : la carte contient la paroi
/// et l'espace libre observé devant elle, comme en vol.
mapping::VoxelMap wallMap() {
  mapping::VoxelMap map;
  std::vector<Vec3> wall;
  for (double y = -5; y <= 5; y += 0.05)
    for (double z = 0; z <= 6; z += 0.05) wall.emplace_back(12.0, y, z);
  for (int i = 0; i < 2; ++i) {
    map.insertScan(Vec3(0, -3, 3), wall);
    map.insertScan(Vec3(0, 3, 3), wall);
  }
  return map;
}

/// Observation idéale d'un point `target` depuis une caméra en `cam` orientée selon x.
HotspotObservation observe(const Vec3& cam, const Vec3& target, double t) {
  HotspotObservation obs;
  obs.stamp = t;
  obs.world_T_camera.translation() = cam;
  const Vec3 s = cartesianToSpherical(target - cam);
  obs.detection.azimuth = s(1);
  obs.detection.elevation = s(2);
  obs.detection.peak_value = 335.0;
  return obs;
}

}  // namespace

TEST(AnomalyMapper, GeolocatesOnSurface) {
  const auto map = wallMap();
  const AnomalyMapper mapper;
  const Vec3 hotspot(12.0, 1.5, 3.2);
  const auto p = mapper.geolocate(observe(Vec3(0, 0, 3), hotspot, 0), map);
  ASSERT_TRUE(p);
  EXPECT_LT((*p - hotspot).norm(), 0.35);
}

TEST(AnomalyMapper, MergesViewsAndConfirms) {
  const auto map = wallMap();
  AnomalyMapper mapper;
  const Vec3 hotspot(12.0, -2.0, 2.0);
  for (int k = 0; k < 4; ++k) {
    // Vues prises depuis des positions différentes le long d'un passage.
    mapper.addObservation(observe(Vec3(0, -4.0 + 2.0 * k, 3.0), hotspot, k), map);
  }
  const auto confirmed = mapper.confirmed();
  ASSERT_EQ(confirmed.size(), 1u);
  EXPECT_EQ(confirmed[0].observations, 4);
  EXPECT_LT((confirmed[0].position - hotspot).norm(), 0.35);
}

TEST(AnomalyMapper, RejectsRaysArrivingThroughUnknownSpace) {
  // Paroi connue seulement par des retours (pas d'espace libre observé devant elle) :
  // la géolocalisation n'est pas fiable, elle est refusée.
  mapping::VoxelMap map;
  std::vector<Vec3> wall;
  for (double y = -5; y <= 5; y += 0.1)
    for (double z = 0; z <= 6; z += 0.1) wall.emplace_back(12.0, y, z);
  map.insertHits(wall, 2.0f);
  EXPECT_FALSE(AnomalyMapper().geolocate(observe(Vec3(0, 0, 3), Vec3(12, 0, 3), 0), map));
}

TEST(AnomalyMapper, IgnoresRaysThatHitNothing) {
  const auto map = wallMap();
  AnomalyMapper mapper;
  // Point chaud vu vers le ciel (rien dans la carte) : pas de géolocalisation.
  EXPECT_EQ(mapper.addObservation(observe(Vec3(0, 0, 3), Vec3(0, 0, 30), 0), map), -1);
  EXPECT_TRUE(mapper.anomalies().empty());
}

namespace {

/// Même forme que px4_msgs/VehicleOdometry : drone plein nord, à plat, 2 m au-dessus.
struct FakePx4Odometry {
  std::uint8_t pose_frame{kPx4PoseFrameNed};
  std::uint8_t velocity_frame{kPx4VelocityFrameNed};
  float position[3]{3.f, 1.f, -2.f};
  float q[4]{1.f, 0.f, 0.f, 0.f};
  float velocity[3]{1.f, 0.f, 0.f};
  float angular_velocity[3]{0.f, 0.f, 0.f};
};

}  // namespace

TEST(Px4Odometry, ConvertsNedAndBodyVelocity) {
  const auto ned = px4OdometryToEnu(FakePx4Odometry{});
  ASSERT_TRUE(ned);
  EXPECT_LT((ned->position - Vec3(1, 3, 2)).norm(), 1e-6);
  EXPECT_LT((ned->velocity_body - Vec3(1, 0, 0)).norm(), 1e-6);  // vers l'avant

  FakePx4Odometry msg;
  msg.velocity_frame = kPx4VelocityFrameBodyFrd;
  msg.velocity[1] = 2.f;  // vers la droite
  const auto body = px4OdometryToEnu(msg);
  ASSERT_TRUE(body);
  EXPECT_LT((body->velocity_body - Vec3(1, -2, 0)).norm(), 1e-6);
}

TEST(Px4Odometry, RejectsUnknownFramesAndInvalidValues) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  FakePx4Odometry msg;
  msg.pose_frame = 2;  // FRD : cap arbitraire
  EXPECT_FALSE(px4OdometryToEnu(msg));
  msg = {};
  msg.velocity_frame = 0;  // inconnu
  EXPECT_FALSE(px4OdometryToEnu(msg));
  msg = {};
  msg.position[2] = nan;
  EXPECT_FALSE(px4OdometryToEnu(msg));
  msg = {};
  msg.velocity[0] = nan;
  EXPECT_FALSE(px4OdometryToEnu(msg));
  msg = {};
  msg.q[0] = nan;
  EXPECT_FALSE(px4OdometryToEnu(msg));
  msg = {};
  msg.q[0] = 0.f;  // quaternion nul
  EXPECT_FALSE(px4OdometryToEnu(msg));
}
