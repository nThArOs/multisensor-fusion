/// @file inspection_sim.cpp
/// @brief Vol d'inspection simulé en boucle fermée, avec bilan et export de trajectoire.
///
/// Usage : inspection_sim [trajectoire.csv]
#include <cstdio>

#include "inspection/inspection_flight.hpp"

using namespace perception::inspection_sim;

int main(int argc, char** argv) {
  InspectionFlight flight(InspectionWorld::makeDefault(), FlightConfig{});
  const FlightReport r = flight.run();

  std::printf("Mission d'inspection : %s en %.1f s, %.0f m parcourus\n",
              r.mission_completed ? "terminee" : "INCOMPLETE", r.duration_s, r.path_length_m);
  std::printf("Distance minimale aux obstacles : %.2f m\n", r.min_clearance_m);
  std::printf("Carte : %zu voxels occupes\n", r.occupied_voxels);
  std::printf("Points chauds : %d / %d trouves, erreur moyenne %.2f m, %d fausse(s) alerte(s)\n",
              r.hotspots_found, r.hotspots_total, r.mean_localization_error_m, r.false_anomalies);
  for (const auto& a : r.anomalies) {
    std::printf("  anomalie #%d : (%.2f, %.2f, %.2f) m, %.0f K, %d vues\n", a.id, a.position.x(),
                a.position.y(), a.position.z(), a.peak_value, a.observations);
  }

  if (argc > 1) {
    if (FILE* f = std::fopen(argv[1], "w")) {
      std::fprintf(f, "t,x,y,z,yaw,waypoint\n");
      for (const auto& s : r.trajectory) {
        std::fprintf(f, "%.2f,%.3f,%.3f,%.3f,%.3f,%zu\n", s.t, s.position.x(), s.position.y(),
                     s.position.z(), s.yaw, s.waypoint);
      }
      std::fclose(f);
      std::printf("Trajectoire ecrite dans %s\n", argv[1]);
    }
  }
  return r.mission_completed ? 0 : 1;
}
