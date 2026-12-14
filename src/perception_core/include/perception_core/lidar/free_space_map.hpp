/// @file free_space_map.hpp
/// @brief Carte d'espace libre : repère les points apparus là où le lidar voyait à travers.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "perception_core/common/sensor_data.hpp"

namespace perception::lidar {

/// Ce que la carte sait d'un point.
enum class Novelty : signed char {
  Unknown,  ///< hors de la bande de hauteur ou sous les rayons déjà passés : ne compte pas
  Known,    ///< rien ne dit qu'il vient d'arriver
  Fresh,    ///< il occupe de l'espace vu libre juste avant
};

struct FreeSpaceParams {
  double cell_m{0.4};
  double half_size_m{200.0};  ///< demi-côté de la fenêtre glissante centrée sur le porteur
  double min_height_m{0.3};   ///< au-dessus du sol : un rayon plus bas ne libère rien
  double max_height_m{1.5};   ///< au-delà, un rayon passe au-dessus d'un véhicule sans le voir
  double stop_short_m{0.8};   ///< fin de rayon ignorée, pour ne pas libérer le bord de l'obstacle
  int min_free_scans{3};      ///< balayages traversants avant de croire une cellule libre
  double window_s{1.5};       ///< durée pendant laquelle une occupation nouvelle reste une preuve
  double height_margin_m{0.2};  ///< un rayon passé plus haut que le point ne prouve rien
};

/// @brief Grille 2D en repère monde. Le centroïde d'un objet fixe glisse quand le porteur roule,
///        mais sa surface n'apparaît jamais dans une cellule déjà observée libre.
///
/// La fenêtre suit le porteur : les cellules qui en sortent sont oubliées. Un recul de l'horloge
/// de plus d'une seconde vide la carte, dont les dates n'auraient plus de sens.
class FreeSpaceMap {
 public:
  explicit FreeSpaceMap(const FreeSpaceParams& params = {});

  /// @param points tous les retours (sol compris), repère porteur, z = 0 au sol
  /// @param obstacles retours hors sol, même repère
  /// @param sensor position du lidar dans le repère porteur
  void integrate(const std::vector<PointXYZI>& points, const std::vector<PointXYZI>& obstacles,
                 const Vec3& sensor, const Pose& world_T_base, Time stamp);

  /// @brief Juge un point obstacle après `integrate` du balayage qui le contient.
  Novelty judge(const PointXYZI& point, const Pose& world_T_base, Time stamp) const;

 private:
  struct Cell {
    Time occupied_since{0};
    std::int32_t free_scans{0};
    bool occupied{false};
    bool was_free{false};
    float low_ray_m{std::numeric_limits<float>::infinity()};  ///< rayon le plus bas passé ici
    std::uint32_t free_mark{0};  ///< dernier balayage ayant traversé la cellule
    std::uint32_t hit_mark{0};   ///< dernier balayage ayant touché la cellule
  };

  /// Indice de la cellule, ou -1 hors fenêtre.
  std::ptrdiff_t index(double x, double y) const;
  /// Place de la cellule de réseau (i, j) dans le tableau torique.
  std::size_t slot(int i, int j) const;
  /// Recentre la fenêtre sur le porteur et vide les cellules qui y entrent.
  void follow(double x, double y);

  FreeSpaceParams params_;
  int side_;
  std::vector<Cell> cells_;
  bool centred_{false};
  double origin_x_{0}, origin_y_{0};  ///< origine fixe du réseau de cellules
  int first_i_{0}, first_j_{0};       ///< première cellule de la fenêtre
  Time last_stamp_{0};
  std::uint32_t scan_{0};
};

}  // namespace perception::lidar
