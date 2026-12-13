/// @file scenario_test.cpp
/// @brief Tests d'intégration : scénario complet lidar + radar (clutter) + caméra IR.
#include <gtest/gtest.h>

#include "scenario/synthetic_scenario.hpp"

using perception::scenario::ScenarioConfig;
using perception::scenario::SyntheticScenario;

TEST(Scenario, FusionOfAllSensorsTracksBothTargets) {
  const auto score = SyntheticScenario(ScenarioConfig{}).evaluate();
  EXPECT_EQ(score.confirmed_tracks_at_end, 2);
  EXPECT_EQ(score.id_switches, 0);
  EXPECT_LT(score.rmse_position, 0.4);
  EXPECT_LT(score.rmse_velocity, 0.5);
}

TEST(Scenario, FusionBeatsRadarAlone) {
  ScenarioConfig radar_only;
  radar_only.use_lidar = false;
  radar_only.use_camera = false;
  const auto radar_score = SyntheticScenario(radar_only).evaluate();
  const auto fused_score = SyntheticScenario(ScenarioConfig{}).evaluate();
  EXPECT_LT(fused_score.rmse_position, radar_score.rmse_position);
}
