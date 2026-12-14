#include <gtest/gtest.h>

#include "perception_core/navigation/attention.hpp"
#include "perception_core/navigation/obstacle_avoider.hpp"

using perception::Vec3;
using namespace perception::nav;

TEST(ObstacleAvoider, GoesStraightWhenFree) {
  ObstacleAvoider avoider;
  const auto cmd = avoider.update({}, {}, 0.0);
  EXPECT_NEAR(cmd.heading, 0.0, 0.05);
  EXPECT_NEAR(cmd.speed, 1.5, 1e-6);
}

TEST(ObstacleAvoider, SteersAroundWall) {
  std::vector<Vec3> wall;
  for (double y = -2.0; y <= 6.0; y += 0.3) wall.emplace_back(8.0, y, 0.0);
  ObstacleAvoider avoider;
  const auto cmd = avoider.update(wall, {}, 0.0);
  EXPECT_LT(cmd.heading, -0.3);  // le passage est à droite
}

TEST(ObstacleAvoider, LeavesWallItIsScraping) {
  std::vector<Vec3> wall;
  for (double x = -5.0; x <= 15.0; x += 0.3) wall.emplace_back(x, -1.2, 0.0);
  ObstacleAvoider avoider;
  const auto cmd = avoider.update(wall, {}, 0.0);
  EXPECT_GT(cmd.heading, 0.1);  // s'écarte vers la gauche
  EXPECT_GT(cmd.speed, 0.0);
}

TEST(Attention, PrefersObjectAheadOfHeading) {
  AttentionSelector selector;
  const std::vector<Candidate> c{{Vec3(-10, 0, 0)}, {Vec3(14, 0, 0)}};
  const auto target = selector.select(c, Vec3::Zero(), 0.0, 1.0);
  ASSERT_TRUE(target);
  EXPECT_GT(target->position.x(), 0.0);
  selector.report("voiture", 0.6, 2.0);
  const auto next = selector.select(c, Vec3::Zero(), 0.0, 2.1);
  ASSERT_TRUE(next);
  EXPECT_LT(next->position.x(), 0.0);  // le premier est déjà vérifié
}
