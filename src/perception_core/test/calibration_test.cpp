/// @file calibration_test.cpp
/// @brief Tests du module de calibration.
#include <gtest/gtest.h>

#include <random>

#include "perception_core/calibration/extrinsic_calibrator.hpp"
#include "perception_core/calibration/pinhole_camera.hpp"
#include "perception_core/calibration/time_offset.hpp"
#include "perception_core/common/geometry.hpp"

using namespace perception;
using namespace perception::calib;

TEST(PinholeCamera, ProjectAndBearingRoundTrip) {
  const auto cam = PinholeCamera::fromHorizontalFov(640, 480, 1.0);
  const Vec3 p(20.0, 3.0, -1.0);  // devant, à gauche, en dessous
  const auto px = cam.project(p);
  ASSERT_TRUE(px);
  EXPECT_LT(px->x(), cam.cx);  // à gauche -> u plus petit
  EXPECT_GT(px->y(), cam.cy);  // en dessous -> v plus grand
  EXPECT_NEAR((cam.bearing(*px) - p.normalized()).norm(), 0.0, 1e-9);
  EXPECT_FALSE(cam.project(Vec3(-5, 0, 0)));  // derrière la caméra
}

TEST(RigidRegistration, RecoversKnownTransform) {
  const Pose truth = poseFromRpy(0.02, -0.05, 0.3, Vec3(1.2, -0.4, 0.8));
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-20, 20);
  std::vector<Vec3> src, dst;
  for (int i = 0; i < 12; ++i) {
    src.emplace_back(u(rng), u(rng), 0.2 * u(rng));
    dst.push_back(truth * src.back());
  }
  const auto fit = fitRigid(src, dst);
  ASSERT_TRUE(fit);
  EXPECT_LT(fit->rmse, 1e-9);
  EXPECT_LT((fit->transform.translation() - truth.translation()).norm(), 1e-9);
  EXPECT_LT(rotationAngle(fit->transform.linear(), truth.linear()), 1e-9);
}

TEST(RigidRegistration, RejectsCollinearPoints) {
  const std::vector<Vec3> pts{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
  EXPECT_FALSE(fitRigid(pts, pts));
}

TEST(RigidRegistration, RansacHandlesOutliers) {
  const Pose truth = poseFromRpy(0.0, 0.01, -0.2, Vec3(0.5, 0.2, -0.3));
  std::mt19937 rng(2);
  std::uniform_real_distribution<double> u(-30, 30);
  std::normal_distribution<double> noise(0, 0.02);
  std::vector<Vec3> src, dst;
  for (int i = 0; i < 60; ++i) {
    src.emplace_back(u(rng), u(rng), 0.1 * u(rng));
    Vec3 d = truth * src.back() + Vec3(noise(rng), noise(rng), noise(rng));
    if (i % 3 == 0) d += Vec3(u(rng), u(rng), 0);  // 1/3 de mauvaises associations
    dst.push_back(d);
  }
  const auto fit = fitRigidRansac(src, dst, {0.1});
  ASSERT_TRUE(fit);
  EXPECT_GE(fit->num_inliers, 38u);
  EXPECT_LT((fit->transform.translation() - truth.translation()).norm(), 0.05);
  EXPECT_LT(rotationAngle(fit->transform.linear(), truth.linear()), 0.005);
}

TEST(ExtrinsicCalibrator, LidarToRadarFromMovingTargets) {
  const Pose radar_T_lidar = poseFromRpy(0.0, 0.02, 0.05, Vec3(-1.0, 0.1, -0.9));
  const Pose rough_guess = poseFromRpy(0, 0, 0, Vec3(-0.8, 0.0, -1.0));  // mètre ruban
  ExtrinsicCalibrator calibrator(rough_guess);
  std::mt19937 rng(4);
  std::normal_distribution<double> noise(0, 0.05);

  for (int k = 0; k < 40; ++k) {
    const double t = 0.5 * k;
    const std::vector<Vec3> lidar{{20 + 0.5 * t, 5 - 0.3 * t, 1.0},
                                  {35 - 0.4 * t, -8 + 0.6 * t, 2.0},
                                  {50, 12 - 0.5 * t, 0.5 + 0.1 * t}};
    std::vector<Vec3> radar;
    for (const auto& p : lidar) {
      radar.push_back(radar_T_lidar * p + Vec3(noise(rng), noise(rng), noise(rng)));
    }
    radar.emplace_back(80, -30, 0);  // fausse alarme
    calibrator.addScan(lidar, radar);
  }

  const std::size_t pairs_with_guess = calibrator.numPairs();
  const auto fit = calibrator.solve();
  ASSERT_TRUE(fit);
  // Les cibles lointaines, mal associées avec l'estimation initiale, le sont ensuite.
  EXPECT_GT(calibrator.numPairs(), pairs_with_guess);
  EXPECT_GE(calibrator.numPairs(), 110u);
  EXPECT_LT((fit->transform.translation() - radar_T_lidar.translation()).norm(), 0.05);
  EXPECT_LT(rotationAngle(fit->transform.linear(), radar_T_lidar.linear()), 0.005);
}

TEST(Reprojection, ZeroForPerfectCalibration) {
  const auto cam = PinholeCamera::fromHorizontalFov(640, 480, 1.2);
  const Pose cam_T_lidar = poseFromRpy(0, 0, 0.01, Vec3(-0.5, 0, 0.2));
  const std::vector<Vec3> points{{20, 2, 0}, {30, -4, 1}, {15, 0, -0.5}};
  std::vector<Vec2> pixels;
  for (const auto& p : points) pixels.push_back(*cam.project(cam_T_lidar * p));

  EXPECT_NEAR(meanReprojectionError(cam, cam_T_lidar, points, pixels), 0.0, 1e-9);
  const Pose wrong = poseFromRpy(0, 0, 0.03, Vec3(-0.5, 0, 0.2));
  EXPECT_GT(meanReprojectionError(cam, wrong, points, pixels), 5.0);
}

TEST(TimeOffset, RecoversSensorLatency) {
  const double latency = 0.137;  // b est en retard : b(t + tau) = a(t)
  const auto signal = [](double t) { return 30.0 + 5.0 * std::sin(0.7 * t) + 0.3 * t; };
  TimeSeries a, b;
  for (int i = 0; i < 400; ++i) a.emplace_back(0.05 * i, signal(0.05 * i));                // 20 Hz
  for (int i = 0; i < 280; ++i) b.emplace_back(0.0714 * i, signal(0.0714 * i - latency));  // 14 Hz

  const auto result = estimateTimeOffset(a, b, 0.5, 0.01);
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->offset_s, latency, 0.005);
}
