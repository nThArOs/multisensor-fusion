/// @file mapping_test.cpp
/// @brief Tests de la carte d'occupation 3D.
#include <gtest/gtest.h>

#include "perception_core/mapping/voxel_map.hpp"

using namespace perception;
using namespace perception::mapping;

namespace {

/// Mur plan x = 10, de y = -3 à 3 et z = 0 à 4, vu depuis l'origine à z = 2.
std::vector<Vec3> wallScan() {
  std::vector<Vec3> pts;
  for (double y = -3; y <= 3; y += 0.1)
    for (double z = 0; z <= 4; z += 0.1) pts.emplace_back(10.0, y, z);
  return pts;
}

}  // namespace

TEST(VoxelMap, MarksHitsOccupiedAndRaysFree) {
  VoxelMap map;
  const Vec3 origin(0, 0, 2);
  for (int i = 0; i < 3; ++i) map.insertScan(origin, wallScan());
  EXPECT_TRUE(map.isOccupied(Vec3(10.05, 0, 2)));
  EXPECT_FALSE(map.isOccupied(Vec3(5, 0, 2)));
  EXPECT_GT(map.numOccupied(), 300u);
  // Inflation : 0,8 m devant le mur est dans la marge de sécurité, 3 m non.
  EXPECT_TRUE(map.isInflated(Vec3(9.2, 0, 2)));
  EXPECT_FALSE(map.isInflated(Vec3(7.0, 0, 2)));
}

TEST(VoxelMap, FreeSpaceClearsStaleObstacles) {
  VoxelMap map;
  const Vec3 origin(0, 0, 2);
  map.insertScan(origin, {Vec3(5, 0, 2)});
  map.insertScan(origin, {Vec3(5, 0, 2)});
  ASSERT_TRUE(map.isOccupied(Vec3(5, 0, 2)));
  // L'obstacle a disparu : des rayons passent au travers à plusieurs reprises.
  for (int i = 0; i < 10; ++i) map.insertScan(origin, {Vec3(12, 0, 2)});
  EXPECT_FALSE(map.isOccupied(Vec3(5, 0, 2)));
  EXPECT_FALSE(map.isInflated(Vec3(5, 0, 2)));  // l'inflation suit
}

TEST(VoxelMap, ThinObstacleSurvivesPassThroughRays) {
  VoxelMap map;
  const Vec3 origin(0, 0, 2);
  // Un seul retour sur un câble, suivi de rayons du même scan qui le frôlent et le
  // traversent dans le même voxel.
  std::vector<Vec3> scan{Vec3(5.05, 0.05, 2.05)};
  for (int i = 0; i < 20; ++i) scan.emplace_back(12.0, 0.12, 2.12);
  for (int i = 0; i < 3; ++i) map.insertScan(origin, scan);
  EXPECT_TRUE(map.isOccupied(Vec3(5.05, 0.05, 2.05)));
}

TEST(VoxelMap, OneUpdatePerVoxelPerScan) {
  VoxelMap map;
  // Cent retours dans le même voxel comptent pour une seule observation.
  map.insertScan(Vec3(0, 0, 2), std::vector<Vec3>(100, Vec3(5, 0, 2)));
  EXPECT_FALSE(map.isOccupied(Vec3(5, 0, 2)));
  map.insertScan(Vec3(0, 0, 2), {Vec3(5, 0, 2)});
  EXPECT_TRUE(map.isOccupied(Vec3(5, 0, 2)));
}

TEST(VoxelMap, RaycastFindsSurface) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) map.insertScan(Vec3(0, 0, 2), wallScan());
  const auto d = map.raycast(Vec3(0, 0, 2), Vec3(1, 0, 0), 30.0);
  ASSERT_TRUE(d);
  EXPECT_NEAR(*d, 10.0, map.params().resolution);
  EXPECT_FALSE(map.raycast(Vec3(0, 0, 2), Vec3(-1, 0, 0), 30.0));
}

TEST(VoxelMap, SegmentCheckUsesInflation) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) map.insertScan(Vec3(0, 0, 2), wallScan());
  EXPECT_FALSE(map.segmentIsFree(Vec3(5, 0, 2), Vec3(15, 0, 2)));      // traverse le mur
  EXPECT_TRUE(map.segmentIsFree(Vec3(5, 0, 2), Vec3(5, 8, 2)));        // longe à 5 m
  EXPECT_FALSE(map.segmentIsFree(Vec3(9.5, -6, 2), Vec3(9.5, 6, 2)));  // trop près
}

TEST(VoxelMap, OccupiedCentersRoundTrip) {
  VoxelMap map;
  map.insertHits({Vec3(1.1, -2.3, 0.6)}, 2.0f);
  const auto centers = map.occupiedCenters();
  ASSERT_EQ(centers.size(), 1u);
  EXPECT_LT((centers[0] - Vec3(1.125, -2.375, 0.625)).norm(), 1e-9);
}
