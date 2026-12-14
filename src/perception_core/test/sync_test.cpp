/// @file sync_test.cpp
/// @brief Tests du module de synchronisation temporelle.
#include <gtest/gtest.h>

#include "perception_core/common/geometry.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_core/sync/reorder_buffer.hpp"
#include "perception_core/sync/sensor_monitor.hpp"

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

TEST(TimedBuffer, RestartsAfterABackwardsClockJump) {
  TimedBuffer<int> buffer(5.0);
  buffer.push(100.0, 1);
  buffer.push(100.1, 2);
  buffer.push(2.0, 3);  // simulation relancée
  buffer.push(2.1, 4);
  ASSERT_EQ(buffer.size(), 2u);
  EXPECT_EQ(buffer.latest()->second, 4);
  buffer.push(1e9, 5);  // horodatage aberrant : le flux normal reprend ensuite
  buffer.push(2.2, 6);
  EXPECT_EQ(buffer.latest()->second, 6);
}

TEST(ReorderBuffer, RestartsAfterABackwardsClockJump) {
  ReorderBuffer<int> buffer(0.1);
  buffer.observeClock(100.0);
  buffer.push(99.9, 1);
  buffer.push(100.05, 2);
  EXPECT_EQ(buffer.popReady(100.1).size(), 1u);
  EXPECT_TRUE(buffer.observeClock(2.0));
  EXPECT_EQ(buffer.pending(), 0u);
  EXPECT_TRUE(buffer.push(1.95, 3));
  EXPECT_EQ(buffer.popReady(2.1).size(), 1u);
  EXPECT_FALSE(buffer.observeClock(2.05));  // léger recul : rien à faire
}

TEST(ReorderBuffer, RejectsFarFutureStampsAndStaysBounded) {
  ReorderBuffer<int> buffer(0.1, 1.0, 3);
  buffer.observeClock(10.0);
  EXPECT_FALSE(buffer.push(1e9, 0));
  EXPECT_EQ(buffer.rejectedFuture(), 1u);
  for (int k = 0; k < 5; ++k) EXPECT_TRUE(buffer.push(10.0 + 0.01 * k, k));
  EXPECT_EQ(buffer.pending(), 3u);
  EXPECT_EQ(buffer.overflowed(), 2u);
  const auto ready = buffer.popReady(11.0);
  ASSERT_EQ(ready.size(), 3u);
  EXPECT_EQ(ready.front().second, 2);  // les plus anciens ont été abandonnés
}

TEST(SensorMonitor, AbsentThenOkThenStale) {
  SensorMonitor monitor;
  EXPECT_EQ(monitor.health(5.0, 1.0), SensorHealth::Absent);
  monitor.markUsed(5.0);
  EXPECT_EQ(monitor.health(5.5, 1.0), SensorHealth::Ok);
  EXPECT_EQ(monitor.health(6.5, 1.0), SensorHealth::Stale);
}

TEST(EgoMotion, SensorVelocityIncludesTheLeverArm) {
  EgoMotion ego;
  // Porteur sur place, cap à +90°, qui tourne à 0,5 rad/s ; capteur 2 m devant.
  const Pose heading = poseFromRpy(0, 0, kPi / 2, Vec3::Zero());
  ego.addOdometry(0.0, heading, Vec3::Zero());
  ego.addOdometry(1.0, heading, Vec3::Zero());
  for (int i = 0; i <= 200; ++i) ego.addImu(yawRateSample(i * 0.005, 0.5));
  Pose mount = Pose::Identity();
  mount.translation() = Vec3(2, 0, 0);
  const auto v = ego.sensorVelocityAt(0.5, mount);
  ASSERT_TRUE(v);
  EXPECT_NEAR(v->x(), -1.0, 1e-9);
  EXPECT_NEAR(v->y(), 0.0, 1e-9);
}
