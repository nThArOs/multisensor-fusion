/// @file inspection_flight_test.cpp
/// @brief Test d'intégration : vol d'inspection complet en boucle fermée.
#include <gtest/gtest.h>

#include "inspection/inspection_flight.hpp"

using namespace perception::inspection_sim;

TEST(InspectionFlight, CompletesMissionSafelyAndFindsHotspots) {
  const FlightReport r = InspectionFlight(InspectionWorld::makeDefault(), FlightConfig{}).run();
  EXPECT_TRUE(r.mission_completed);
  EXPECT_GT(r.min_clearance_m, 0.5);  // jamais à moins de 50 cm d'un obstacle
  EXPECT_EQ(r.hotspots_found, r.hotspots_total);
  EXPECT_LT(r.mean_localization_error_m, 0.5);
  EXPECT_EQ(r.false_anomalies, 0);
}
