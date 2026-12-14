/// @file planning_test.cpp
/// @brief Tests du planificateur local et de la mission.
#include <gtest/gtest.h>

#include "perception_core/common/geometry.hpp"
#include "perception_core/planning/command_retry.hpp"
#include "perception_core/planning/local_planner.hpp"
#include "perception_core/planning/mission.hpp"
#include "perception_core/planning/sensor_watchdog.hpp"

using namespace perception;
using namespace perception::planning;

namespace {

mapping::VoxelMap mapWithWall() {
  // Mur x = 5, y ∈ [-3, 3], z ∈ [0, 6] (le drone doit le contourner).
  mapping::VoxelMap map;
  std::vector<Vec3> wall;
  for (double y = -3; y <= 3; y += 0.1)
    for (double z = 0; z <= 6; z += 0.1) wall.emplace_back(5.0, y, z);
  map.insertHits(wall, 2.0f);
  return map;
}

/// Intègre les commandes du planificateur (vitesse parfaitement suivie).
struct FlightResult {
  bool reached{false};
  double min_clearance{1e9};
};
FlightResult fly(const LocalPlanner& planner, const mapping::VoxelMap& map, Vec3 p,
                 const Vec3& goal, double wall_x) {
  FlightResult r;
  Vec3 v = Vec3::Zero();
  for (int k = 0; k < 600 && !r.reached; ++k) {
    v = planner.plan(p, v, goal, map).velocity;
    p += v * 0.1;
    // Distance au mur réel (boîte fine en x = wall_x).
    const Vec3 nearest(wall_x, std::clamp(p.y(), -3.0, 3.0), std::clamp(p.z(), 0.0, 6.0));
    r.min_clearance = std::min(r.min_clearance, (p - nearest).norm());
    r.reached = (p - goal).norm() < 0.4;
  }
  return r;
}

}  // namespace

TEST(LocalPlanner, GoesStraightInFreeSpace) {
  mapping::VoxelMap empty;
  LocalPlanner planner;
  const auto cmd = planner.plan(Vec3(0, 0, 3), Vec3::Zero(), Vec3(20, 0, 3), empty);
  EXPECT_FALSE(cmd.blocked);
  EXPECT_NEAR(cmd.velocity.normalized().x(), 1.0, 1e-6);
  EXPECT_NEAR(cmd.velocity.norm(), planner.params().max_speed, 1e-6);
}

TEST(LocalPlanner, StopsAtGoal) {
  mapping::VoxelMap empty;
  const auto cmd = LocalPlanner().plan(Vec3(1, 1, 1), Vec3::Zero(), Vec3(1.1, 1, 1), empty);
  EXPECT_LT(cmd.velocity.norm(), 1e-9);
}

TEST(LocalPlanner, AvoidsWallAndReachesGoal) {
  const auto map = mapWithWall();
  const LocalPlanner planner;
  const auto result = fly(planner, map, Vec3(0, 0, 3), Vec3(10, 0, 3), 5.0);
  EXPECT_TRUE(result.reached);
  EXPECT_GT(result.min_clearance, 0.6);  // marge de sécurité respectée
}

TEST(LocalPlanner, EscapesFromInflatedZone) {
  const auto map = mapWithWall();
  // Départ à 0,5 m du mur, dans la zone gonflée : le planificateur doit s'en éloigner.
  const auto cmd = LocalPlanner().plan(Vec3(4.5, 0, 3), Vec3::Zero(), Vec3(0, 0, 3), map);
  EXPECT_FALSE(cmd.blocked);
  EXPECT_LT(cmd.velocity.x(), 0.0);
}

TEST(Mission, OrbitInspectionFacesStructure) {
  const auto wps = makeOrbitInspection(Vec3(0, 0, 0), Vec3(20, 0, 0), 10.0, {4.0, 8.0}, 8);
  ASSERT_EQ(wps.size(), 1u + 2u * 9u + 1u);
  EXPECT_NEAR(wps.front().position.z(), 4.0, 1e-9);  // décollage
  for (std::size_t i = 1; i + 1 < wps.size(); ++i) {
    const Vec3 to_center = Vec3(20, 0, 0) - wps[i].position;
    EXPECT_NEAR(std::hypot(to_center.x(), to_center.y()), 10.0, 1e-9);
    EXPECT_NEAR(wrapAngle(std::atan2(to_center.y(), to_center.x()) - wps[i].yaw), 0.0, 1e-9);
  }
}

TEST(Mission, AdvancesAfterHold) {
  MissionManager mission({{Vec3(0, 0, 1), 0, 1.0}, {Vec3(5, 0, 1), 0, 0.0}});
  EXPECT_EQ(mission.update(Vec3(3, 0, 1), 0.0), &mission.waypoints()[0]);
  mission.update(Vec3(0, 0, 1.1), 1.0);  // atteint : début du stationnement
  EXPECT_EQ(mission.index(), 0u);
  mission.update(Vec3(0, 0, 1.1), 2.1);  // stationnement écoulé
  EXPECT_EQ(mission.index(), 1u);
  mission.update(Vec3(5, 0, 1), 2.2);
  EXPECT_TRUE(mission.finished());
}

TEST(Mission, SkipsUnreachableWaypointThenAborts) {
  const Vec3 stuck(0, 0, 1);
  MissionManager mission({{Vec3(5, 0, 1)},
                          {Vec3(0, 0, 1)},
                          {Vec3(9, 0, 1)},
                          {Vec3(9, 9, 1)},
                          {Vec3(0, 9, 1)},
                          {Vec3(0, 5, 1)}},
                         0.6, 10.0, 3);
  mission.update(stuck, 0.0);
  mission.update(stuck, 9.0);
  EXPECT_EQ(mission.index(), 0u);
  mission.update(stuck, 10.0);  // délai écoulé : sauté
  EXPECT_EQ(mission.index(), 1u);
  mission.update(stuck, 11.0);  // atteint : le compteur de sauts consécutifs repart de zéro
  EXPECT_EQ(mission.index(), 2u);
  mission.update(stuck, 21.0);
  mission.update(stuck, 31.0);
  EXPECT_FALSE(mission.finished());
  EXPECT_EQ(mission.update(stuck, 41.0), nullptr);
  EXPECT_TRUE(mission.aborted());
  EXPECT_TRUE(mission.finished());
  EXPECT_EQ(mission.skipped(), 4u);
  EXPECT_FALSE(mission.completed());
}

TEST(Mission, IsNotCompletedWhenAWaypointWasSkipped) {
  const Vec3 here(0, 0, 1);
  MissionManager skipped({{Vec3(5, 0, 1)}, {here}}, 0.6, 10.0);
  skipped.update(here, 0.0);
  skipped.update(here, 10.0);  // premier point sauté
  skipped.update(here, 11.0);  // dernier point atteint
  EXPECT_TRUE(skipped.finished());
  EXPECT_FALSE(skipped.aborted());
  EXPECT_FALSE(skipped.completed());

  MissionManager reached({{here}}, 0.6, 10.0);
  reached.update(here, 0.0);
  EXPECT_TRUE(reached.completed());
}

TEST(SensorWatchdog, HoldsThenLandsWhenASensorStops) {
  SensorWatchdog dog;  // odométrie 0,5 s, lidar 1 s, atterrissage après 3 s
  dog.feedOdometry(0.0);
  EXPECT_EQ(dog.check(0.1), FlightHealth::kWaiting);  // pas encore de lidar
  dog.feedLidar(0.1);
  EXPECT_EQ(dog.check(0.2), FlightHealth::kOk);
  EXPECT_EQ(dog.check(0.8), FlightHealth::kHold);  // odométrie périmée
  dog.feedOdometry(1.0);
  EXPECT_EQ(dog.check(1.0), FlightHealth::kOk);  // reprise
  dog.feedOdometry(2.0);
  EXPECT_EQ(dog.check(2.0), FlightHealth::kHold);  // lidar périmé
  dog.feedOdometry(5.0);
  EXPECT_EQ(dog.check(5.0), FlightHealth::kLand);
  dog.feedOdometry(6.0);
  dog.feedLidar(6.0);
  EXPECT_EQ(dog.check(6.0), FlightHealth::kLand);  // décision définitive
}

TEST(CommandRetry, ResendsUntilAcceptedOrExhausted) {
  CommandRetry retry(1.0, 3);
  retry.accept();  // acquittement d'une commande jamais envoyée
  EXPECT_FALSE(retry.accepted());
  EXPECT_TRUE(retry.shouldSend(0.0));
  EXPECT_FALSE(retry.shouldSend(0.5));
  EXPECT_TRUE(retry.shouldSend(1.0));
  EXPECT_TRUE(retry.shouldSend(2.0));
  EXPECT_FALSE(retry.failed(2.5));  // on attend encore le dernier acquittement
  EXPECT_FALSE(retry.shouldSend(3.0));
  EXPECT_TRUE(retry.failed(3.0));

  CommandRetry ok(1.0, 3);
  EXPECT_TRUE(ok.shouldSend(0.0));
  ok.accept();
  EXPECT_FALSE(ok.shouldSend(5.0));
  EXPECT_FALSE(ok.failed(5.0));
}
