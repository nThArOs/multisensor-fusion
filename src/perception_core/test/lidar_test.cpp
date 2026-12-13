/// @file lidar_test.cpp
/// @brief Tests de la chaîne lidar.
#include <gtest/gtest.h>

#include <algorithm>
#include <random>

#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/lidar/cpu_preprocessor.hpp"
#include "perception_core/lidar/lidar_detector.hpp"

using namespace perception;
using namespace perception::lidar;

namespace {

/// Scène synthétique (repère capteur, capteur à 1,5 m) : un sol plan + deux boîtes 1x1x2 m.
std::vector<PointXYZI> syntheticScene() {
  std::vector<PointXYZI> cloud;
  std::mt19937 rng(5);
  std::normal_distribution<float> noise(0.f, 0.02f);
  for (float x = -20; x <= 40; x += 0.25f)
    for (float y = -20; y <= 20; y += 0.25f) cloud.push_back({x, y, -1.5f + noise(rng), 10.f});

  const auto add_box = [&](float cx, float cy) {
    for (float x = cx - 0.5f; x <= cx + 0.5f; x += 0.08f)
      for (float y = cy - 0.5f; y <= cy + 0.5f; y += 0.08f)
        for (float z = -1.4f; z <= 0.5f; z += 0.08f) cloud.push_back({x, y, z, 50.f});
  };
  add_box(10.f, 2.f);
  add_box(20.f, -5.f);
  cloud.push_back({0.2f, 0.1f, 0.f, 1.f});  // trop proche (porteur)
  cloud.push_back({NAN, 1.f, 1.f, 1.f});    // point invalide
  return cloud;
}

Pose baseTlidar() {
  Pose p = Pose::Identity();
  p.translation() = Vec3(0, 0, 1.5);
  return p;
}

}  // namespace

TEST(CpuPreprocessor, AveragesPointsPerVoxel) {
  PreprocessParams params;
  params.voxel_size = 1.0;
  params.min_range = 0.0;
  CpuPreprocessor pre(params);
  const std::vector<PointXYZI> pts{
      {5.1f, 0.1f, 0.1f, 1.f}, {5.3f, 0.3f, 0.3f, 3.f}, {7.5f, 0.5f, 0.5f, 5.f}};
  const auto out = pre.process(pts, Pose::Identity());
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[0].x, 5.2f, 1e-5);
  EXPECT_NEAR(out[0].intensity, 2.f, 1e-5);
}

TEST(CpuPreprocessor, FiltersRangeHeightAndNaN) {
  PreprocessParams params;
  params.voxel_size = 0.0;
  params.min_range = 1.0;
  params.max_range = 30.0;
  params.max_z = 5.0;
  CpuPreprocessor pre(params);
  const std::vector<PointXYZI> pts{
      {0.5f, 0, 0, 1}, {10, 0, 0, 1}, {40, 0, 0, 1}, {10, 0, 8, 1}, {NAN, 0, 0, 1}};
  const auto out = pre.process(pts, Pose::Identity());
  ASSERT_EQ(out.size(), 1u);
  EXPECT_FLOAT_EQ(out[0].x, 10.f);
}

TEST(PreprocessorFactory, FallsBackToCpuWithoutGpu) {
  const auto pre = makePreprocessor(PreprocessParams{}, ComputeBackend::Auto);
  if (!gpu::isAvailable()) EXPECT_EQ(pre->backend(), "cpu");
  EXPECT_EQ(makePreprocessor(PreprocessParams{}, ComputeBackend::Cpu)->backend(), "cpu");
}

// Exécuté seulement sur une machine équipée d'un GPU.
TEST(CudaPreprocessor, MatchesCpu) {
  if (!gpu::isAvailable()) GTEST_SKIP() << "aucun GPU CUDA";
  PreprocessParams params;
  params.voxel_size = 0.15;
  CpuPreprocessor cpu(params);
  const auto cuda = gpu::makeCudaPreprocessor(params);
  ASSERT_TRUE(cuda);
  const auto scene = syntheticScene();
  const auto a = cpu.process(scene, baseTlidar());
  const auto b = cuda->process(scene, baseTlidar());
  // Même nombre de voxels, à l'arrondi flottant près pour les points en limite de voxel.
  ASSERT_NEAR(static_cast<double>(a.size()), static_cast<double>(b.size()), 0.01 * a.size());
  if (a.size() != b.size()) return;
  std::size_t matching = 0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    matching += std::abs(a[i].x - b[i].x) < 1e-3f && std::abs(a[i].y - b[i].y) < 1e-3f &&
                std::abs(a[i].z - b[i].z) < 1e-3f;
  }
  EXPECT_GT(matching, static_cast<std::size_t>(0.99 * a.size()));
}

TEST(GroundSegmenter, FindsHorizontalPlane) {
  CpuPreprocessor pre(PreprocessParams{});
  const auto seg = GroundSegmenter().segment(pre.process(syntheticScene(), baseTlidar()));
  EXPECT_NEAR(seg.plane(2), 1.0, 0.01);  // normale verticale
  EXPECT_NEAR(seg.plane(3), 0.0, 0.05);  // à z = 0 dans le repère porteur
  EXPECT_GT(seg.num_ground, seg.obstacles.size());
}

TEST(EuclideanClusterer, RejectsTooSmallClusters) {
  const std::vector<PointXYZI> pts{{0, 0, 0, 1}, {0.1f, 0, 0, 1}};
  EXPECT_TRUE(EuclideanClusterer().cluster(pts).empty());
}

TEST(LidarDetector, DetectsTwoObjectsAboveGround) {
  LidarDetectorConfig config;
  config.preprocess.voxel_size = 0.15;
  config.cluster.tolerance = 0.5;
  LidarDetector detector(config);

  auto detections = detector.detect(syntheticScene(), baseTlidar());
  ASSERT_EQ(detections.size(), 2u);
  std::sort(detections.begin(), detections.end(),
            [](const auto& a, const auto& b) { return a.centroid.x() < b.centroid.x(); });
  EXPECT_NEAR(detections[0].centroid.x(), 10.0, 0.15);
  EXPECT_NEAR(detections[0].centroid.y(), 2.0, 0.15);
  EXPECT_NEAR(detections[1].centroid.x(), 20.0, 0.15);
  EXPECT_NEAR(detections[1].centroid.y(), -5.0, 0.15);
  EXPECT_NEAR(detections[0].size.z(), 1.7, 0.3);

  const auto& stats = detector.lastStats();
  EXPECT_GT(stats.input_points, stats.voxels);
  EXPECT_GT(stats.ground_points, 0u);
}
