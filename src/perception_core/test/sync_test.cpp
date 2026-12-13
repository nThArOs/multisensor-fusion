/// @file sync_test.cpp
/// @brief Tests du module de synchronisation temporelle.
#include <gtest/gtest.h>

#include "perception_core/common/geometry.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_core/sync/reorder_buffer.hpp"

using namespace perception;
using namespace perception::sync;

namespace {
double yawOf(const Pose& p) { return std::atan2(p.linear()(1, 0), p.linear()(0, 0)); }

ImuSample yawRateSample(Time t, double rate) {
  ImuSample s;
  s.stamp = t;
  s.angular_velocity = Vec3(0, 0, rate);
  return s;
}
}  // namespace

TEST(TimedBuffer, KeepsChronologicalOrderAndBrackets) {
  TimedBuffer<int> buffer(10.0);
  buffer.push(1.0, 1);
  buffer.push(3.0, 3);
  buffer.push(2.0, 2);  // arrive en retard
  ASSERT_EQ(buffer.size(), 3u);
  EXPECT_EQ(buffer.entries()[1].second, 2);

  const auto br = buffer.bracket(2.5);
  ASSERT_TRUE(br);
  EXPECT_DOUBLE_EQ(br->first->first, 2.0);
  EXPECT_DOUBLE_EQ(br->second->first, 3.0);
  EXPECT_FALSE(buffer.bracket(3.5));
}

TEST(TimedBuffer, DropsSamplesOutsideWindow) {
  TimedBuffer<int> buffer(1.0);
  for (int i = 0; i < 30; ++i) buffer.push(0.1 * i, i);
  EXPECT_LE(buffer.entries().back().first - buffer.entries().front().first, 1.0 + 1e-9);
}

TEST(PoseBuffer, InterpolatesRotationAndTranslation) {
  PoseBuffer poses;
  poses.push(0.0, poseFromRpy(0, 0, 0, Vec3::Zero()));
  poses.push(1.0, poseFromRpy(0, 0, kPi / 2, Vec3(10, 0, 0)));
  const auto p = poses.at(0.5);
  ASSERT_TRUE(p);
  EXPECT_NEAR(yawOf(*p), kPi / 4, 1e-9);
  EXPECT_NEAR(p->translation().x(), 5.0, 1e-9);
  EXPECT_FALSE(poses.at(1.5));  // pas d'extrapolation
}

TEST(ImuIntegrator, IntegratesConstantYawRate) {
  ImuIntegrator imu;
  for (int i = 0; i <= 400; ++i) imu.push(yawRateSample(i * 0.005, 0.5));

  const auto dq = imu.deltaRotation(0.3, 1.3);
  ASSERT_TRUE(dq);
  const Eigen::AngleAxisd aa(*dq);
  EXPECT_NEAR(aa.angle(), 0.5, 1e-9);
  EXPECT_NEAR(aa.axis().z(), 1.0, 1e-9);

  const auto back = imu.deltaRotation(1.3, 0.3);  // sens inverse = rotation conjuguée
  ASSERT_TRUE(back);
  EXPECT_NEAR((*dq * *back).vec().norm(), 0.0, 1e-9);
}

TEST(EgoMotion, InterpolatesThenExtrapolatesWithImu) {
  EgoMotion ego(0.25);
  ego.addOdometry(0.0, poseFromRpy(0, 0, 0, Vec3(0, 0, 0)), Vec3(1, 0, 0));
  ego.addOdometry(1.0, poseFromRpy(0, 0, 0, Vec3(1, 0, 0)), Vec3(1, 0, 0));
  for (int i = 0; i <= 300; ++i) ego.addImu(yawRateSample(i * 0.005, 0.2));

  const auto mid = ego.poseAt(0.5);
  ASSERT_TRUE(mid);
  EXPECT_NEAR(mid->translation().x(), 0.5, 1e-9);

  const auto ahead = ego.poseAt(1.1);
  ASSERT_TRUE(ahead);
  EXPECT_NEAR(ahead->translation().x(), 1.1, 1e-9);
  EXPECT_NEAR(yawOf(*ahead), 0.02, 1e-6);
  EXPECT_FALSE(ego.poseAt(2.0));  // au-delà de la limite d'extrapolation
}

TEST(ReorderBuffer, ReleasesInOrderAndRejectsLateMeasurements) {
  ReorderBuffer<int> buffer(0.1);
  buffer.push(0.30, 3);
  buffer.push(0.10, 1);
  buffer.push(0.20, 2);

  const auto ready = buffer.popReady(0.45);
  ASSERT_EQ(ready.size(), 3u);
  EXPECT_EQ(ready[0].second, 1);
  EXPECT_EQ(ready[1].second, 2);
  EXPECT_EQ(ready[2].second, 3);

  EXPECT_FALSE(buffer.push(0.25, 99));  // plus ancienne que la dernière libérée
  EXPECT_EQ(buffer.dropped(), 1u);

  buffer.push(0.5, 5);
  EXPECT_TRUE(buffer.popReady(0.55).empty());  // encore dans la fenêtre de latence
  EXPECT_EQ(buffer.popReady(0.61).size(), 1u);
}

TEST(Geometry, WrapAngle) {
  EXPECT_NEAR(wrapAngle(3 * kPi / 2), -kPi / 2, 1e-12);
  EXPECT_NEAR(wrapAngle(-3 * kPi / 2), kPi / 2, 1e-12);
  EXPECT_NEAR(wrapAngle(kPi), kPi, 1e-12);
}
