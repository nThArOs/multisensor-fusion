/// @file free_space_map.cpp
#include "perception_core/lidar/free_space_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace perception::lidar {

FreeSpaceMap::FreeSpaceMap(const FreeSpaceParams& params)
    : params_(params),
      side_(static_cast<int>(std::ceil(2.0 * params.half_size_m / params.cell_m))),
      cells_(static_cast<std::size_t>(side_) * side_) {}

std::ptrdiff_t FreeSpaceMap::index(double x, double y) const {
  const int i = static_cast<int>(std::floor((x - origin_x_) / params_.cell_m));
  const int j = static_cast<int>(std::floor((y - origin_y_) / params_.cell_m));
  if (i < first_i_ || j < first_j_ || i >= first_i_ + side_ || j >= first_j_ + side_) return -1;
  return static_cast<std::ptrdiff_t>(slot(i, j));
}

std::size_t FreeSpaceMap::slot(int i, int j) const {
  const int a = ((i % side_) + side_) % side_;
  const int b = ((j % side_) + side_) % side_;
  return static_cast<std::size_t>(a) * side_ + b;
}

void FreeSpaceMap::follow(double x, double y) {
  const int first_i = static_cast<int>(std::floor((x - origin_x_) / params_.cell_m)) - side_ / 2;
  const int first_j = static_cast<int>(std::floor((y - origin_y_) / params_.cell_m)) - side_ / 2;
  const int di = first_i - first_i_, dj = first_j - first_j_;
  if (std::abs(di) >= side_ || std::abs(dj) >= side_) {
    std::fill(cells_.begin(), cells_.end(), Cell{});
  } else {
    // Les lignes et colonnes quittées réutilisent la place de celles qui entrent.
    for (int k = 0; k < std::abs(di); ++k) {
      const int i = di > 0 ? first_i_ + k : first_i + side_ + k;
      for (int j = 0; j < side_; ++j) cells_[slot(i, j)] = Cell{};
    }
    for (int k = 0; k < std::abs(dj); ++k) {
      const int j = dj > 0 ? first_j_ + k : first_j + side_ + k;
      for (int i = 0; i < side_; ++i) cells_[slot(i, j)] = Cell{};
    }
  }
  first_i_ = first_i;
  first_j_ = first_j;
}

void FreeSpaceMap::integrate(const std::vector<PointXYZI>& points,
                             const std::vector<PointXYZI>& obstacles, const Vec3& sensor,
                             const Pose& world_T_base, Time stamp) {
  if (centred_ && stamp < last_stamp_ - 1.0) {
    std::fill(cells_.begin(), cells_.end(), Cell{});
    first_i_ = first_j_ = 0;
    centred_ = false;
  }
  last_stamp_ = stamp;
  if (!centred_) {
    origin_x_ = world_T_base.translation().x() - params_.half_size_m;
    origin_y_ = world_T_base.translation().y() - params_.half_size_m;
    centred_ = true;
  } else {
    follow(world_T_base.translation().x(), world_T_base.translation().y());
  }
  ++scan_;

  // Les impacts d'abord : une cellule touchée par ce balayage n'est pas libérée par lui.
  std::vector<std::ptrdiff_t> hits, freed;
  for (const auto& p : obstacles) {
    if (p.z < params_.min_height_m || p.z > params_.max_height_m) continue;
    const Vec3 world = world_T_base * Vec3(p.x, p.y, p.z);
    const auto k = index(world.x(), world.y());
    if (k < 0 || cells_[k].hit_mark == scan_) continue;
    cells_[k].hit_mark = scan_;
    hits.push_back(k);
  }

  const double step = 0.5 * params_.cell_m;
  const Vec3 from = world_T_base * sensor;
  for (const auto& p : points) {
    const Vec3 to = world_T_base * Vec3(p.x, p.y, p.z);
    const Vec3 ray = to - from;
    const double length = ray.head<2>().norm();
    for (double s = step; s < length - params_.stop_short_m; s += step) {
      const double f = s / length;
      // Hauteur dans le repère porteur : le sol est à z = 0 sous le véhicule.
      const double height = sensor.z() + f * (p.z - sensor.z());
      if (height < params_.min_height_m || height > params_.max_height_m) continue;
      const auto k = index(from.x() + f * ray.x(), from.y() + f * ray.y());
      if (k < 0) continue;
      Cell& cell = cells_[k];
      if (cell.hit_mark == scan_) continue;
      cell.low_ray_m = std::min(cell.low_ray_m, static_cast<float>(height));
      if (cell.free_mark == scan_) continue;
      cell.free_mark = scan_;
      freed.push_back(k);
    }
  }

  for (const auto k : freed) {
    ++cells_[k].free_scans;
    cells_[k].occupied = false;
  }
  for (const auto k : hits) {
    Cell& cell = cells_[k];
    if (cell.occupied) continue;
    cell.occupied = true;
    cell.occupied_since = stamp;
    cell.was_free = cell.free_scans >= params_.min_free_scans;
    cell.free_scans = 0;
  }
}

Novelty FreeSpaceMap::judge(const PointXYZI& point, const Pose& world_T_base, Time stamp) const {
  if (point.z < params_.min_height_m || point.z > params_.max_height_m) return Novelty::Unknown;
  const Vec3 world = world_T_base * Vec3(point.x, point.y, point.z);
  const auto k = index(world.x(), world.y());
  if (k < 0) return Novelty::Unknown;
  const Cell& cell = cells_[k];
  if (!cell.occupied || !cell.was_free || stamp - cell.occupied_since > params_.window_s) {
    return Novelty::Known;
  }
  // Les rayons passés plus haut (au-dessus d'un muret) ne disent rien de ce qu'il y a dessous.
  if (point.z + params_.height_margin_m < cell.low_ray_m) return Novelty::Unknown;
  // Un voisin occupé depuis longtemps : bord d'une structure fixe que le bruit fait déborder.
  for (int di = -1; di <= 1; ++di) {
    for (int dj = -1; dj <= 1; ++dj) {
      const auto n = index(world.x() + di * params_.cell_m, world.y() + dj * params_.cell_m);
      if (n < 0) continue;
      const Cell& other = cells_[n];
      if (other.occupied && stamp - other.occupied_since > params_.window_s) return Novelty::Known;
    }
  }
  return Novelty::Fresh;
}

}  // namespace perception::lidar
