/// @file frames_test.cpp
/// @brief Tests des conversions de repères PX4 (NED/FRD) <-> ROS (ENU/FLU).
#include <gtest/gtest.h>

#include "perception_core/common/frames.hpp"

using namespace perception;
using namespace perception::frames;

TEST(Frames, PositionNedToEnu) {
  // 10 m au Nord, 2 m à l'Est, 5 m d'altitude (z NED = -5).
  const Vec3 enu = nedToEnu(Vec3(10, 2, -5));
  EXPECT_TRUE(enu.isApprox(Vec3(2, 10, 5)));
  EXPECT_TRUE(enuToNed(enu).isApprox(Vec3(10, 2, -5)));
}

TEST(Frames, YawConversionsAreInverse) {
  EXPECT_NEAR(yawNedToEnu(0.0), kPi / 2, 1e-12);  // cap Nord = 90° en ENU
  EXPECT_NEAR(yawEnuToNed(0.0), kPi / 2, 1e-12);  // Est en ENU = cap 90°
  for (double y = -3.0; y < 3.0; y += 0.37) {
    EXPECT_NEAR(wrapAngle(yawNedToEnu(yawEnuToNed(y)) - y), 0.0, 1e-12);
  }
}

TEST(Frames, AttitudeNedFrdToEnuFlu) {
  // Drone à plat, nez au Nord : en ROS, l'axe x du corps pointe vers +y (Nord).
  const Mat3 r = enuFluFromNedFrd(Eigen::Quaterniond::Identity());
  EXPECT_TRUE((r * Vec3::UnitX()).isApprox(Vec3::UnitY()));
  EXPECT_TRUE((r * Vec3::UnitZ()).isApprox(Vec3::UnitZ()));  // le haut reste le haut
  // Cap Est (90° NED) : nez vers +x ENU.
  const Eigen::Quaterniond east(Eigen::AngleAxisd(kPi / 2, Vec3::UnitZ()));
  EXPECT_TRUE((enuFluFromNedFrd(east) * Vec3::UnitX()).isApprox(Vec3::UnitX(), 1e-9));
}
