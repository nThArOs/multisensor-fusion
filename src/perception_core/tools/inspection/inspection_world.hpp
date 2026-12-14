/// @file inspection_world.hpp
/// @brief Scène synthétique d'inspection : géométrie, points chauds et capteurs simulés.
///
/// Sert de « simulateur de poche » pour valider en boucle fermée la cartographie,
/// l'évitement d'obstacles et la géolocalisation infrarouge, sans Gazebo ni PX4.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "perception_core/calibration/pinhole_camera.hpp"
#include "perception_core/common/geometry.hpp"
#include "perception_core/common/sensor_data.hpp"

namespace perception::inspection_sim {

/// Boîte orientée en lacet (bâtiment, pylône, arbre...).
struct Box {
  std::string name;
  Vec3 center;
  Vec3 half_size;
  double yaw{0};

  /// Point exprimé dans le repère de la boîte.
  Vec3 toLocal(const Vec3& p) const {
    return Eigen::AngleAxisd(-yaw, Vec3::UnitZ()) * (p - center);
  }

  /// Intersection rayon / boîte (méthode des dalles), distance d'entrée.
  std::optional<double> intersect(const Vec3& origin, const Vec3& dir) const {
    const Vec3 o = toLocal(origin);
    const Vec3 d = Eigen::AngleAxisd(-yaw, Vec3::UnitZ()) * dir;
    double t_near = -std::numeric_limits<double>::infinity();
    double t_far = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
      if (std::abs(d(k)) < 1e-12) {
        if (std::abs(o(k)) > half_size(k)) return std::nullopt;
        continue;
      }
      double t1 = (-half_size(k) - o(k)) / d(k);
      double t2 = (half_size(k) - o(k)) / d(k);
      if (t1 > t2) std::swap(t1, t2);
      t_near = std::max(t_near, t1);
      t_far = std::min(t_far, t2);
      if (t_near > t_far) return std::nullopt;
    }
    if (t_far < 0) return std::nullopt;
    return std::max(t_near, 0.0);
  }

  /// Distance signée point / boîte (négative à l'intérieur).
  double distance(const Vec3& p) const {
    const Vec3 q = toLocal(p).cwiseAbs() - half_size;
    return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
  }
};

/// Défaut thermique sur une surface (panneau qui chauffe, fuite d'isolation...).
struct HotSpot {
  Vec3 position;
  Vec3 normal;  ///< normale sortante de la surface
  double temperature_k{335};
};

class InspectionWorld {
 public:
  std::vector<Box> boxes;
  std::vector<HotSpot> hotspots;
  Vec3 structure_center{Vec3::Zero()};  ///< centre de l'ouvrage à inspecter

  /// @brief Site par défaut : un bâtiment à inspecter, un pylône sur la trajectoire
  ///        d'orbite, des arbres sur le chemin de décollage et un abri.
  static InspectionWorld makeDefault() {
    InspectionWorld w;
    w.structure_center = Vec3(20, 0, 0);
    w.boxes = {{"batiment", Vec3(20, 0, 5), Vec3(5, 4, 5), 0.0},
               {"pylone", Vec3(29.4, 3.9, 6), Vec3(0.4, 0.4, 6), 0.0},
               {"arbre_1", Vec3(5, 0.5, 3), Vec3(1, 1, 3), 0.3},
               {"arbre_2", Vec3(12, -11, 3.5), Vec3(1.2, 1.2, 3.5), 0.0},
               {"abri", Vec3(26, -10, 1.5), Vec3(2, 1.5, 1.5), 0.4}};
    w.hotspots = {{Vec3(15.0, -1.5, 3.0), Vec3(-1, 0, 0), 338},
                  {Vec3(22.0, -4.0, 7.0), Vec3(0, -1, 0), 345},
                  {Vec3(25.0, 2.0, 2.5), Vec3(1, 0, 0), 332},
                  {Vec3(17.0, 4.0, 5.5), Vec3(0, 1, 0), 340}};
    return w;
  }

  /// Premier impact d'un rayon sur la scène (boîtes + sol z = 0).
  std::optional<double> raycast(const Vec3& origin, const Vec3& dir, double max_range) const {
    double best = max_range;
    bool hit = false;
    for (const auto& b : boxes) {
      if (const auto t = b.intersect(origin, dir); t && *t < best) {
        best = *t;
        hit = true;
      }
    }
    if (dir.z() < -1e-9) {
      const double t = -origin.z() / dir.z();
      if (t > 0 && t < best) {
        best = t;
        hit = true;
      }
    }
    return hit ? std::optional<double>(best) : std::nullopt;
  }

  /// Distance aux obstacles (sol exclu : le décollage part du sol).
  double clearance(const Vec3& p) const {
    double d = std::numeric_limits<double>::infinity();
    for (const auto& b : boxes) d = std::min(d, b.distance(p));
    return d;
  }
};

// --------------------------------------------------------------------------- capteurs --

/// Lidar 3D tournant (type 16 nappes), monté sous le drone.
struct LidarModel {
  int beams{16};
  double min_elevation_deg{-30}, max_elevation_deg{15};
  int azimuth_steps{180};
  double max_range{40}, noise_sigma{0.02};

  std::vector<Vec3> scan(const InspectionWorld& world, const Pose& world_T_lidar,
                         std::mt19937& rng) const {
    std::normal_distribution<double> noise(0.0, noise_sigma);
    std::vector<Vec3> points;
    for (int b = 0; b < beams; ++b) {
      const double el =
          (min_elevation_deg + (max_elevation_deg - min_elevation_deg) * b / (beams - 1)) * kPi /
          180.0;
      for (int a = 0; a < azimuth_steps; ++a) {
        const double az = 2.0 * kPi * a / azimuth_steps;
        const Vec3 dir = world_T_lidar.linear() * sphericalToCartesian(1.0, az, el);
        if (const auto t = world.raycast(world_T_lidar.translation(), dir, max_range)) {
          points.push_back(world_T_lidar.translation() + dir * (*t + noise(rng)));
        }
      }
    }
    return points;
  }
};

/// Radar courte portée vers l'avant : peu de faisceaux larges, bruit plus fort.
struct RadarModel {
  double fov_azimuth_deg{60}, fov_elevation_deg{18};
  int azimuth_beams{11}, elevation_beams{3};
  double max_range{60}, noise_sigma{0.15};

  std::vector<Vec3> scan(const InspectionWorld& world, const Pose& world_T_radar,
                         std::mt19937& rng) const {
    std::normal_distribution<double> noise(0.0, noise_sigma);
    std::vector<Vec3> points;
    for (int i = 0; i < azimuth_beams; ++i) {
      const double az = (-0.5 + double(i) / (azimuth_beams - 1)) * fov_azimuth_deg * kPi / 180;
      for (int j = 0; j < elevation_beams; ++j) {
        const double el =
            (-0.5 + double(j) / (elevation_beams - 1)) * fov_elevation_deg * kPi / 180;
        const Vec3 dir = world_T_radar.linear() * sphericalToCartesian(1.0, az, el);
        if (const auto t = world.raycast(world_T_radar.translation(), dir, max_range)) {
          points.push_back(world_T_radar.translation() + dir * (*t + noise(rng)));
        }
      }
    }
    return points;
  }
};

/// Caméra infrarouge : produit les détections de points chauds visibles.
struct ThermalCameraModel {
  calib::PinholeCamera camera{calib::PinholeCamera::fromHorizontalFov(320, 240, 1.2)};
  double max_range{35};
  double pixel_noise{0.7};

  std::vector<BearingDetection> observe(const InspectionWorld& world, const Pose& world_T_camera,
                                        std::mt19937& rng) const {
    std::normal_distribution<double> noise(0.0, pixel_noise);
    std::vector<BearingDetection> detections;
    const Vec3 origin = world_T_camera.translation();
    for (const auto& h : world.hotspots) {
      const Vec3 to_spot = h.position - origin;
      const double range = to_spot.norm();
      if (range > max_range || h.normal.dot(-to_spot) <= 0) continue;  // face cachée
      // Ligne de vue dégagée jusqu'au point chaud ?
      const auto t = world.raycast(origin, to_spot / range, range + 1.0);
      if (!t || std::abs(*t - range) > 0.3) continue;
      const auto px = camera.project(world_T_camera.inverse() * h.position);
      if (!px) continue;  // hors du champ
      BearingDetection d;
      d.pixel = *px + Vec2(noise(rng), noise(rng));
      const Vec3 s = cartesianToSpherical(camera.bearing(d.pixel));
      d.azimuth = s(1);
      d.elevation = s(2);
      d.peak_value = h.temperature_k;
      d.area_px = 9;
      detections.push_back(d);
    }
    return detections;
  }
};

}  // namespace perception::inspection_sim
