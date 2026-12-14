/// @file inspection_test.cpp
/// @brief Tests de la géolocalisation des points chauds.
#include <gtest/gtest.h>

#include "perception_core/common/geometry.hpp"
#include "perception_core/inspection/anomaly_mapper.hpp"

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
