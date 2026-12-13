/// @file tracking_test.cpp
/// @brief Tests unitaires du pisteur et de ses briques.
#include <gtest/gtest.h>

#include "perception_core/radar/radar_model.hpp"
#include "perception_core/tracking/assignment.hpp"
#include "perception_core/tracking/measurement_model.hpp"
#include "perception_core/tracking/multi_target_tracker.hpp"

using namespace perception;
using namespace perception::tracking;

TEST(Assignment, FindsOptimalSquareAssignment) {
  const std::vector<std::vector<double>> cost{{4, 1, 3}, {2, 0, 5}, {3, 2, 2}};
  const auto a = solveAssignment(cost);
  // Optimum : (0,1)=1 + (1,0)=2 + (2,2)=2 = 5
  EXPECT_EQ(a[0], 1);
  EXPECT_EQ(a[1], 0);
  EXPECT_EQ(a[2], 2);
}

TEST(Assignment, HandlesRectangularAndForbidden) {
  const double F = kForbiddenCost;
  const std::vector<std::vector<double>> cost{{1, F}, {F, F}, {F, 3}};
  const auto a = solveAssignment(cost);
  EXPECT_EQ(a[0], 0);
  EXPECT_EQ(a[1], -1);
  EXPECT_EQ(a[2], 1);
}

TEST(Assignment, Chi2Thresholds) {
  EXPECT_NEAR(chi2Threshold(2, 0.999), 13.82, 0.6);
  EXPECT_NEAR(chi2Threshold(3, 0.999), 16.27, 0.6);
}

TEST(MotionModel, ConstantVelocityPrediction) {
  StateVec x;
  x << 0, 0, 0, 2, -1, 0;
  StateCov P = StateCov::Identity();
  ConstantVelocityModel(1.0, 0.2).predict(x, P, 1.5);
  EXPECT_NEAR(x(0), 3.0, 1e-12);
  EXPECT_NEAR(x(1), -1.5, 1e-12);
  EXPECT_GT(P(0, 0), 1.0);  // l'incertitude augmente
}

TEST(MeasurementModel, RadarJacobianMatchesFiniteDifferences) {
  RadarMeasurement m;
  m.detection =
      radar::idealMeasurement(Pose::Identity(), Vec3::Zero(), Vec3(30, 10, 2), Vec3(1, -2, 0));
  StateVec x;
  x << 30, 10, 2, 1, -2, 0;
  const auto lin = makeMeasurementModel(m)->linearize(x);
  EXPECT_EQ(lin.dimension(), 4);
  EXPECT_LT(lin.innovation.norm(), 1e-9);                    // état exact : innovation nulle
  EXPECT_NEAR(lin.H(0, 0), 30.0 / std::sqrt(1004.0), 1e-6);  // ∂r/∂px
}

TEST(MeasurementModel, BearingCannotInitiate) {
  EXPECT_FALSE(makeMeasurementModel(BearingMeasurement{})->initialState(10.0));
  EXPECT_TRUE(makeMeasurementModel(CartesianMeasurement{})->initialState(10.0));
}

TEST(MultiTargetTracker, ConfirmsTrackFromLidar) {
  MultiTargetTracker tracker;
  for (int k = 1; k <= 5; ++k) {
    const double t = 0.1 * k;
    CartesianMeasurement c;
    c.position = Vec3(10 + t, 0, 0);
    c.covariance = Mat3::Identity() * 0.01;
    tracker.processScan(t, {{t, 0, c}});
  }
  const auto confirmed = tracker.tracksAt(0.5);
  ASSERT_EQ(confirmed.size(), 1u);
  EXPECT_NEAR(confirmed[0].velocity().x(), 1.0, 0.3);
}

TEST(MultiTargetTracker, RadarWithoutRangeRate) {
  MultiTargetTracker tracker;
  for (int k = 1; k <= 6; ++k) {
    const double t = 0.1 * k;
    RadarMeasurement r;
    r.use_range_rate = false;
    r.detection =
        radar::idealMeasurement(Pose::Identity(), Vec3::Zero(), Vec3(30, 5, 0), Vec3::Zero());
    tracker.processScan(t, {{t, 1, r}});
  }
  const auto tracks = tracker.tracksAt(0.6);
  ASSERT_EQ(tracks.size(), 1u);
  EXPECT_NEAR((tracks[0].position() - Vec3(30, 5, 0)).norm(), 0.0, 0.3);
}

TEST(MultiTargetTracker, BearingOnlyDoesNotCreateTracks) {
  MultiTargetTracker tracker;
  BearingMeasurement b;
  b.detection.azimuth = 0.1;
  tracker.processScan(0.1, {{0.1, 2, b}});
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST(MultiTargetTracker, DeletesStaleTracks) {
  TrackerParams params;
  params.lifecycle.max_coast_s = 1.0;
  MultiTargetTracker tracker(params);
  CartesianMeasurement c;
  for (int k = 1; k <= 4; ++k) tracker.processScan(0.1 * k, {{0.1 * k, 0, c}});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  tracker.processScan(2.0, {});  // plus aucune mesure pendant 1,6 s
  EXPECT_TRUE(tracker.tracks().empty());
}
