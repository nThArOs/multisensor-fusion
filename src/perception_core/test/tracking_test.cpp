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

TEST(MultiTargetTracker, PublishesOnlyMovingTracksWhenFiltering) {
  TrackerParams params;
  params.min_moving_hits = 3;
  MultiTargetTracker tracker(params);
  const Vec3 ego_velocity(2, 0, 0);  // le porteur avance : le décor fixe a du Doppler brut
  for (int k = 0; k < 8; ++k) {
    const double t = 0.1 * k;
    Pose sensor = Pose::Identity();
    sensor.translation() = ego_velocity * t;
    std::vector<Measurement> scan;
    for (const auto& [position, velocity] :
         {std::pair<Vec3, Vec3>{Vec3(30, 10, 0), Vec3::Zero()},
          std::pair<Vec3, Vec3>{Vec3(30 - 3 * t, -10, 0), Vec3(-3, 0, 0)}}) {
      RadarMeasurement r;
      r.sensor = {sensor, ego_velocity};
      r.detection = radar::idealMeasurement(sensor, ego_velocity, position, velocity);
      scan.push_back({t, 1, r});
    }
    tracker.processScan(t, scan);
  }
  EXPECT_EQ(tracker.tracks().size(), 2u);
  const auto published = tracker.tracksAt(0.7);
  ASSERT_EQ(published.size(), 1u);
  EXPECT_LT(published[0].position().y(), 0.0);
}

TEST(MultiTargetTracker, ExistenceDropsWhenVisibleTrackIsMissed) {
  MultiTargetTracker tracker;
  Coverage coverage;
  coverage.sees = [](const Vec3&) { return true; };
  coverage.detection_probability = 0.8;
  CartesianMeasurement c;
  for (int k = 1; k <= 5; ++k) tracker.processScan(0.1 * k, {{0.1 * k, 0, c}}, &coverage);
  const double seen = tracker.tracks().front().existence;
  EXPECT_GT(seen, 0.9);
  for (int k = 6; k <= 8; ++k) tracker.processScan(0.1 * k, {}, &coverage);
  EXPECT_LT(tracker.tracks().front().existence, seen - 0.3);
}

TEST(MultiTargetTracker, FreeSpaceEvidenceProvesMotionWithoutDoppler) {
  TrackerParams params;
  params.min_moving_hits = 3;
  MultiTargetTracker tracker(params);
  for (int k = 0; k < 10; ++k) {
    const double t = 0.1 * k;
    CartesianMeasurement parked, mover;
    parked.position = Vec3(30, 10, 0);
    mover.position = Vec3(30 - 3 * t, -10, 0);
    mover.moving_fraction = 0.9;
    tracker.processScan(t, {{t, 0, parked}, {t, 0, mover}});
  }
  const auto published = tracker.tracksAt(0.9);
  ASSERT_EQ(published.size(), 1u);
  EXPECT_NEAR(published[0].position().y(), -10.0, 0.5);
}

TEST(MultiTargetTracker, MotionProofExpiresForTracksThatDoNotMove) {
  TrackerParams params;
  params.min_moving_hits = 3;
  params.motion_timeout_s = 1.0;
  MultiTargetTracker tracker(params);
  for (int k = 0; k < 40; ++k) {
    const double t = 0.1 * k;
    CartesianMeasurement clutter, mover;
    clutter.position = Vec3(30, 10, 0);
    clutter.moving_fraction = k < 5 ? 0.9 : 0.0;  // preuve fortuite au début seulement
    mover.position = Vec3(30 - 3 * t, -10, 0);
    mover.moving_fraction = k < 5 ? 0.9 : 0.0;  // il continue d'avancer sans nouvelle preuve
    tracker.processScan(t, {{t, 0, clutter}, {t, 0, mover}});
  }
  const auto published = tracker.tracksAt(3.9);
  ASSERT_EQ(published.size(), 1u);
  EXPECT_NEAR(published[0].position().y(), -10.0, 0.5);
}

TEST(MultiTargetTracker, CameraOpinionsAreSpacedInTime) {
  CartesianMeasurement c;
  c.position = Vec3(20, 0, 0);
  TrackerParams params;
  params.class_period_s = 1.0;
  MultiTargetTracker spaced(params), every;
  Coverage camera;
  camera.sees = [](const Vec3&) { return true; };
  camera.classifies = true;
  for (auto* tracker : {&spaced, &every}) {
    tracker->processScan(0.0, {{0.0, 0, c}});
    for (int k = 1; k <= 5; ++k) tracker->processScan(0.1 * k, {}, &camera);
  }
  EXPECT_GT(spaced.tracks().front().vehicle_probability,
            every.tracks().front().vehicle_probability);
}

TEST(MultiTargetTracker, VehicleOnlySensorDoesNotDiscreditOtherObjects) {
  CartesianMeasurement c;
  c.position = Vec3(20, 0, 0);
  MultiTargetTracker tracker;
  tracker.processScan(0.0, {{0.0, 0, c}});
  Coverage camera;
  camera.sees = [](const Vec3&) { return true; };
  camera.detection_probability = 0.5;
  camera.vehicles_only = true;
  Coverage any = camera;
  any.vehicles_only = false;
  MultiTargetTracker other = tracker;
  tracker.processScan(0.1, {}, &camera);
  other.processScan(0.1, {}, &any);
  EXPECT_GT(tracker.tracks().front().existence, other.tracks().front().existence);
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

namespace {
Measurement lidarAt(double t, double x, double y) {
  CartesianMeasurement c;
  c.position = Vec3(x, y, 0);
  c.covariance = Mat3::Identity() * 0.01;
  return {t, 0, c};
}
}  // namespace

TEST(MultiTargetTracker, PrunesOnTheClockWithoutAnyScan) {
  MultiTargetTracker tracker;
  for (int k = 1; k <= 4; ++k) tracker.processScan(0.1 * k, {lidarAt(0.1 * k, 10, 0)});
  tracker.prune(2.0);
  EXPECT_EQ(tracker.tracks().size(), 1u);
  tracker.prune(10.0);
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST(MultiTargetTracker, RestartsWhenStampsJumpBack) {
  MultiTargetTracker tracker;
  for (int k = 0; k < 4; ++k) tracker.processScan(100 + 0.1 * k, {lidarAt(100 + 0.1 * k, 10, 0)});
  for (int k = 0; k < 4; ++k) tracker.processScan(1 + 0.1 * k, {lidarAt(1 + 0.1 * k, 50, 0)});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_NEAR(tracker.tracks().front().position().x(), 50.0, 0.5);
  EXPECT_LT(tracker.lastStamp(), 2.0);
}

TEST(MultiTargetTracker, ShedsMeasurementsAndTracksBeyondTheCaps) {
  TrackerParams params;
  params.max_measurements = 3;
  params.max_tracks = 2;
  MultiTargetTracker tracker(params);
  for (int k = 1; k <= 4; ++k) tracker.processScan(0.1 * k, {lidarAt(0.1 * k, 10, 0)});
  const int confirmed = tracker.tracks().front().id;
  const double t = 0.5;
  tracker.processScan(t, {lidarAt(t, 10, 0), lidarAt(t, 30, 0), lidarAt(t, 50, 0),
                          lidarAt(t, 70, 0), lidarAt(t, 90, 0)});
  EXPECT_EQ(tracker.shedMeasurements(), 2u);
  ASSERT_EQ(tracker.tracks().size(), 2u);
  EXPECT_EQ(tracker.shedTracks(), 1u);
  EXPECT_EQ(tracker.tracks().front().id, confirmed);  // la piste confirmée survit au délestage
}
