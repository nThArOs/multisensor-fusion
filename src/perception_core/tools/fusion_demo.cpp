/// @file fusion_demo.cpp
/// @brief Compare les combinaisons de capteurs sur le scénario synthétique.
///
/// Usage : fusion_demo [nombre_de_tirages]
#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "scenario/synthetic_scenario.hpp"

using perception::scenario::ScenarioConfig;
using perception::scenario::SyntheticScenario;

namespace {

struct SensorSet {
  const char* name;
  bool lidar, radar, camera;
};

constexpr SensorSet kSensorSets[] = {
    {"radar seul", false, true, false},
    {"lidar seul", true, false, false},
    {"radar + camera IR", false, true, true},
    {"lidar + radar", true, true, false},
    {"lidar + radar + camera IR", true, true, true},
};

}  // namespace

int main(int argc, char** argv) {
  const int runs = argc > 1 ? std::max(1, std::atoi(argv[1])) : 10;

  std::printf("Scenario : porteur mobile, 2 cibles qui se croisent, %d tirages\n\n", runs);
  std::printf("%-28s %12s %14s %8s %9s\n", "capteurs", "RMSE pos (m)", "RMSE vit (m/s)", "pistes",
              "switches");

  for (const auto& set : kSensorSets) {
    double pos = 0, vel = 0, tracks = 0, switches = 0;
    for (int r = 0; r < runs; ++r) {
      ScenarioConfig config;
      config.use_lidar = set.lidar;
      config.use_radar = set.radar;
      config.use_camera = set.camera;
      config.seed = 100 + r;
      const auto score = SyntheticScenario(config).evaluate();
      pos += score.rmse_position;
      vel += score.rmse_velocity;
      tracks += score.confirmed_tracks_at_end;
      switches += score.id_switches;
    }
    std::printf("%-28s %12.3f %14.3f %8.1f %9.1f\n", set.name, pos / runs, vel / runs,
                tracks / runs, switches / runs);
  }
  return 0;
}
