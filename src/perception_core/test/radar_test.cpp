/// @file radar_test.cpp
/// @brief Tests du modèle et du simulateur radar.
#include <gtest/gtest.h>

#include "perception_core/radar/radar_simulator.hpp"

using namespace perception;
using namespace perception::radar;

TEST(RadarModel, IdealMeasurementGeometry) {
  const auto d = idealMeasurement(Pose::Identity(), Vec3::Zero(), Vec3(30, 40, 0), Vec3(0, -5, 0));
  EXPECT_NEAR(d.range, 50.0, 1e-9);
  EXPECT_NEAR(d.azimuth, std::atan2(40.0, 30.0), 1e-9);
  EXPECT_NEAR(d.elevation, 0.0, 1e-9);
  EXPECT_NEAR(d.range_rate, -4.0, 1e-9);  // se rapproche
  EXPECT_NEAR((toCartesian(d) - Vec3(30, 40, 0)).norm(), 0.0, 1e-9);
}

TEST(RadarModel, RangeRateAccountsForOwnMotion) {
  // Cible immobile, porteur qui avance vers elle à 3 m/s.
  const auto d = idealMeasurement(Pose::Identity(), Vec3(3, 0, 0), Vec3(50, 0, 0), Vec3::Zero());
  EXPECT_NEAR(d.range_rate, -3.0, 1e-9);
}

TEST(RadarModel, SnrAndDetectionProbability) {
  const RadarParams p;
  EXPECT_GT(snrDb(p, 20, 10), snrDb(p, 100, 10));  // décroît avec la distance
  EXPECT_GT(snrDb(p, 50, 100), snrDb(p, 50, 1));   // croît avec la SER
  EXPECT_NEAR(detectionProbability(p, p.min_snr_db), 0.5, 1e-9);
}

TEST(RadarSimulator, RespectsFieldOfViewAndRange) {
  RadarParams p;
  p.clutter_per_scan = 0;
  RadarSimulator sim(p);
  const std::vector<SimTarget> targets{{Vec3(40, 0, 0), Vec3::Zero(), 10},
                                       {Vec3(0, 40, 0), Vec3::Zero(), 10},    // hors champ (90°)
                                       {Vec3(500, 0, 0), Vec3::Zero(), 10}};  // hors portée
  const auto detections = sim.scan(Pose::Identity(), Vec3::Zero(), targets, false);
  ASSERT_EQ(detections.size(), 1u);
  EXPECT_NEAR(detections[0].range, 40.0, 1e-9);
}

TEST(RadarSimulator, GeneratesPoissonClutter) {
  RadarParams p;
  p.clutter_per_scan = 5;
  RadarSimulator sim(p, 9);
  std::size_t total = 0;
  for (int i = 0; i < 100; ++i) total += sim.scan(Pose::Identity(), Vec3::Zero(), {}).size();
  EXPECT_NEAR(static_cast<double>(total) / 100.0, 5.0, 1.0);
}
