/// @file lidar_test.cpp
/// @brief Tests de la chaîne lidar.
#include <gtest/gtest.h>

#include "perception_core/lidar/sweep_motion.hpp"

#include <algorithm>
#include <random>

#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/gpu/fallback.hpp"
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

namespace {

/// Backend « GPU » qui lève à chaque appel, comme le ferait une erreur CUDA.
struct BrokenPreprocessor final : PointCloudPreprocessor {
  std::vector<PointXYZI> process(const std::vector<PointXYZI>&, const Pose&) override {
    throw std::runtime_error("cudaErrorLaunchFailure");
  }
  std::string backend() const override { return "cuda"; }
};
struct BrokenThreshold final : thermal::ThresholdBackend {
  float apply(const float*, int, float, float, std::uint8_t*) override { throw std::bad_alloc(); }
  std::string name() const override { return "cuda"; }
};

}  // namespace

TEST(GpuFallback, RuntimeErrorSwitchesToCpuForGood) {
  PreprocessParams params;
  gpu::FallbackPreprocessor pre(std::make_unique<BrokenPreprocessor>(),
                                std::make_unique<CpuPreprocessor>(params));
  EXPECT_EQ(pre.backend(), "cuda");
  const auto expected = CpuPreprocessor(params).process(syntheticScene(), baseTlidar());
  EXPECT_EQ(pre.process(syntheticScene(), baseTlidar()).size(), expected.size());
  EXPECT_EQ(pre.backend(), gpu::kFallbackBackendName);
  EXPECT_EQ(pre.process(syntheticScene(), baseTlidar()).size(), expected.size());

  gpu::FallbackThreshold threshold(std::make_unique<BrokenThreshold>(),
                                   std::make_unique<thermal::CpuThresholdBackend>());
  const std::vector<float> image{0, 0, 10, 10};
  std::vector<std::uint8_t> mask(image.size());
  EXPECT_NEAR(threshold.apply(image.data(), 4, 0.5f, 0.0f, mask.data()), 7.5f, 1e-5);
  EXPECT_EQ(threshold.name(), gpu::kFallbackBackendName);
}

TEST(GroundSegmenter, FindsHorizontalPlane) {
  CpuPreprocessor pre(PreprocessParams{});
  const auto seg = GroundSegmenter().segment(pre.process(syntheticScene(), baseTlidar()));
  EXPECT_NEAR(seg.plane(2), 1.0, 0.01);  // normale verticale
  EXPECT_NEAR(seg.plane(3), 0.0, 0.05);  // à z = 0 dans le repère porteur
  EXPECT_GT(seg.num_ground, seg.obstacles.size());
}

TEST(EuclideanClusterer, CompletesTheLengthOfAVehicleSeenFromBehind) {
  std::vector<PointXYZI> rear;
  for (float y = -0.9F; y <= 0.91F; y += 0.1F) {
    for (float z = 0.3F; z <= 1.3F; z += 0.25F) rear.push_back({20.0F, y, z, 1.0F});
  }
  ClusterParams params;
  params.fit_box = true;
  const auto detections = EuclideanClusterer(params).cluster(rear);
  ASSERT_EQ(detections.size(), 1u);
  // Face arrière à 20 m, longueur a priori 4,5 m : centre vers 22,25 m, incertain en x surtout.
  EXPECT_NEAR(detections[0].centroid.x(), 22.25, 0.15);
  EXPECT_NEAR(detections[0].centroid.y(), 0.0, 0.15);
  EXPECT_GT(detections[0].covariance(0, 0), detections[0].covariance(1, 1) + 0.5);
}

TEST(EuclideanClusterer, RejectsTooSmallClusters) {
  const std::vector<PointXYZI> pts{{0, 0, 0, 1}, {0.1f, 0, 0, 1}};
  EXPECT_TRUE(EuclideanClusterer().cluster(pts).empty());
}

TEST(FreeSpaceMap, FlagsOnlyWhatAppearsWhereTheLidarSawThrough) {
  FreeSpaceMap map;
  const Vec3 sensor(0, 0, 2);
  const Pose ego = Pose::Identity();
  // Deux façades lointaines : les rayons qui les atteignent libèrent ce qu'ils traversent.
  const PointXYZI far_ahead{30, 0, 0.5f, 0}, static_object{20, 8, 1.0f, 0};
  for (int k = 0; k < 5; ++k) {
    map.integrate({far_ahead, static_object}, {far_ahead, static_object}, sensor, ego, 0.1 * k);
  }
  const PointXYZI newcomer{20, 0, 1.0f, 0};
  map.integrate({newcomer, static_object}, {newcomer, static_object}, sensor, ego, 0.5);
  EXPECT_EQ(map.judge(newcomer, ego, 0.5), Novelty::Fresh);
  EXPECT_EQ(map.judge(static_object, ego, 0.5), Novelty::Known);
  // Restée en place plus longtemps que la fenêtre, elle n'est plus une preuve.
  map.integrate({newcomer}, {newcomer}, sensor, ego, 3.0);
  EXPECT_EQ(map.judge(newcomer, ego, 3.0), Novelty::Known);
}

TEST(FreeSpaceMap, RaysPassingAboveALowWallProveNothing) {
  FreeSpaceMap map;
  const Vec3 sensor(0, 0, 2);
  const Pose ego = Pose::Identity();
  const PointXYZI far_ahead{30, 0, 1.4f, 0};  // le rayon passe à 1,6 m puis 1,4 m
  for (int k = 0; k < 5; ++k) map.integrate({far_ahead}, {far_ahead}, sensor, ego, 0.1 * k);
  const PointXYZI wall{28, 0, 0.5f, 0};
  map.integrate({wall}, {wall}, sensor, ego, 0.5);
  EXPECT_EQ(map.judge(wall, ego, 0.5), Novelty::Unknown);
}

TEST(FreeSpaceMap, FollowsTheCarrierFarFromItsStartingPoint) {
  FreeSpaceParams params;
  params.half_size_m = 50.0;
  FreeSpaceMap map(params);
  const Vec3 sensor(0, 0, 2);
  const PointXYZI far_ahead{30, 0, 0.5f, 0}, newcomer{20, 0, 1.0f, 0};
  Pose ego = Pose::Identity();
  map.integrate({far_ahead}, {far_ahead}, sensor, ego, 0.0);
  // Le porteur parcourt 500 m, puis observe une zone libre où un objet apparaît.
  double t = 0.0;
  for (int k = 1; k <= 100; ++k) {
    ego.translation() = Vec3(5.0 * k, -3.0 * k, 0);
    map.integrate({far_ahead}, {far_ahead}, sensor, ego, t = 0.1 * k);
  }
  for (int k = 0; k < 5; ++k) {
    map.integrate({far_ahead}, {far_ahead}, sensor, ego, t += 0.1);
  }
  map.integrate({newcomer}, {newcomer}, sensor, ego, t += 0.1);
  EXPECT_EQ(map.judge(newcomer, ego, t), Novelty::Fresh);

  // Simulation relancée : la carte repart de zéro au lieu de tout juger nouveau.
  map.integrate({newcomer}, {newcomer}, sensor, ego, 1.0);
  EXPECT_EQ(map.judge(newcomer, ego, 1.0), Novelty::Known);
}

TEST(FreeSpaceMap, ForgetsCellsThatLeftTheWindow) {
  FreeSpaceParams params;
  params.half_size_m = 50.0;
  FreeSpaceMap map(params);
  const Vec3 sensor(0, 0, 2);
  const PointXYZI far_ahead{30, 0, 0.5f, 0};
  Pose ego = Pose::Identity();
  for (int k = 0; k < 5; ++k) map.integrate({far_ahead}, {far_ahead}, sensor, ego, 0.1 * k);
  // Aller-retour d'un côté complet : la place des cellules a été réutilisée puis rendue.
  ego.translation() = Vec3(100, 0, 0);
  map.integrate({}, {}, sensor, ego, 0.6);
  ego.translation() = Vec3::Zero();
  map.integrate({}, {}, sensor, ego, 0.7);
  const PointXYZI newcomer{20, 0, 1.0f, 0};
  map.integrate({newcomer}, {newcomer}, sensor, ego, 0.8);
  EXPECT_EQ(map.judge(newcomer, ego, 0.8), Novelty::Known);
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

TEST(SweepMotion, DeskewUndoesTheDistortionOfATurningCarrier) {
  // Porteur qui tourne à 0,5 rad/s : 5 m d'écart possible à 100 m en un tour.
  const auto pose = [](Time t) -> std::optional<Pose> {
    Pose p = Pose::Identity();
    p.linear() = Eigen::AngleAxisd(0.5 * t, Vec3::UnitZ()).toRotationMatrix();
    return p;
  };
  const perception::lidar::SweepMotion motion(pose, 1.0, 0.1, Pose::Identity());
  const Vec3 wall(-60.0, -20.0, 1.0);  // début du tour : le plus ancien
  const Vec3 measured = motion.distort(wall);
  EXPECT_GT((measured - wall).norm(), 1.0);
  std::vector<PointXYZI> cloud{{static_cast<float>(measured.x()), static_cast<float>(measured.y()),
                                static_cast<float>(measured.z()), 0.0f}};
  motion.deskew(cloud);
  // La correction est tabulée par secteurs de 10° : près d'un bord, l'écart d'un secteur reste.
  EXPECT_NEAR(cloud[0].x, wall.x(), 0.1);
  EXPECT_NEAR(cloud[0].y, wall.y(), 0.1);
}
