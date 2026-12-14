/// @file voxel_map.hpp
/// @brief Carte d'occupation 3D probabiliste (log-odds) avec inflation incrémentale.
#pragma once

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::mapping {

struct VoxelMapParams {
  double resolution{0.25};     ///< m, côté d'un voxel
  double max_range{40.0};      ///< m, au-delà le rayon ne marque que de l'espace libre
  float log_odds_hit{0.85f};   ///< incrément quand un retour tombe dans le voxel
  float log_odds_miss{-0.4f};  ///< décrément quand un rayon traverse le voxel
  float log_odds_min{-2.0f};
  float log_odds_max{3.5f};
  float occupied_threshold{0.85f};  ///< log-odds au-delà duquel le voxel est occupé (p ≈ 0,7)
  double inflation_radius{1.0};     ///< m, marge de sécurité autour des obstacles
};

/// Indices entiers d'un voxel.
struct VoxelIndex {
  int x{0}, y{0}, z{0};
  bool operator==(const VoxelIndex& o) const { return x == o.x && y == o.y && z == o.z; }
};

/// @brief Carte d'occupation creuse (table de hachage), mise à jour par lancer de rayons.
///
/// - `insertScan` : chaque rayon capteur -> retour libère les voxels traversés
///   (parcours de Amanatides & Woo) et marque le voxel du retour comme occupé.
/// - Une carte « gonflée » de la marge de sécurité est tenue à jour à chaque
///   changement d'état d'un voxel : tester une collision coûte une seule recherche.
/// - Espace inconnu = libre (hypothèse optimiste, adaptée à un lidar 360°).
class VoxelMap {
 public:
  explicit VoxelMap(const VoxelMapParams& params = {});

  /// Chaque voxel reçoit au plus une mise à jour par scan, et un retour l'emporte sur les
  /// rayons qui le traversent : sinon un obstacle fin serait effacé par son propre scan.
  ///
  /// @param origin  position du capteur (repère monde)
  /// @param points  retours du capteur (repère monde)
  void insertScan(const Vec3& origin, const std::vector<Vec3>& points);

  /// @brief Ajoute des retours sans libérer l'espace traversé (capteur peu résolu : radar).
  void insertHits(const std::vector<Vec3>& points, float weight = 0.5f);

  bool isOccupied(const Vec3& p) const;
  /// @brief Vrai si le voxel a été observé libre (traversé par des rayons).
  bool isKnownFree(const Vec3& p) const;
  /// @brief Vrai si `p` est à moins de `inflation_radius` d'un voxel occupé.
  bool isInflated(const Vec3& p) const;

  /// @brief Distance au centre du voxel occupé le plus proche, bornée à la marge
  ///        d'inflation (au-delà, renvoie `inflation_radius + resolution`).
  double clearance(const Vec3& p) const;

  /// @brief Normale locale de la surface autour de `p` (ACP des voxels occupés voisins).
  /// @return nullopt si trop peu de voisins ou si le voisinage n'est pas plan (arête, coin).
  std::optional<Vec3> surfaceNormal(const Vec3& p, int radius_voxels = 2,
                                    double max_planarity_ratio = 0.25) const;

  /// @brief Distance au premier voxel occupé le long d'un rayon (nullopt si aucun).
  std::optional<double> raycast(const Vec3& origin, const Vec3& direction,
                                double max_distance) const;

  /// @brief Vrai si le segment [a, b] ne traverse aucune zone gonflée.
  bool segmentIsFree(const Vec3& a, const Vec3& b) const;

  std::vector<Vec3> occupiedCenters() const;
  std::size_t numOccupied() const { return occupied_count_; }
  std::size_t numKnown() const { return log_odds_.size(); }
  const VoxelMapParams& params() const { return params_; }

  VoxelIndex indexOf(const Vec3& p) const;
  Vec3 centerOf(const VoxelIndex& i) const;

 private:
  static std::int64_t key(const VoxelIndex& i);
  void update(const VoxelIndex& i, float delta);
  void setInflation(const VoxelIndex& center, int delta);

  /// Appelle `visit(index, t_entry)` pour chaque voxel traversé de `a` vers `b`,
  /// voxel de départ compris et voxel d'arrivée exclu. `visit` renvoie false pour arrêter.
  template <class Visit>
  void traverse(const Vec3& a, const Vec3& b, Visit&& visit) const;

  VoxelMapParams params_;
  double inv_resolution_;
  std::vector<VoxelIndex> inflation_offsets_;
  std::unordered_map<std::int64_t, float> log_odds_;
  std::unordered_map<std::int64_t, int> inflation_count_;  ///< nb d'obstacles proches
  std::size_t occupied_count_{0};
  /// Voxels vus par le scan courant (vrai = retour). Membre pour réutiliser la mémoire.
  std::unordered_map<std::int64_t, std::pair<VoxelIndex, bool>> scan_;
};

}  // namespace perception::mapping
