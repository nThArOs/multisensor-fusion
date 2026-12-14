/// @file euclidean_clusterer.hpp
/// @brief Regroupement des points obstacles en objets.
#pragma once

#include <vector>

#include "perception_core/common/sensor_data.hpp"
#include "perception_core/lidar/free_space_map.hpp"

namespace perception::lidar {

struct ClusterParams {
  double tolerance{0.6};  ///< m, distance max entre deux points voisins d'un même objet
  int min_points{5};
  int max_points{20000};
  double max_extent{30.0};  ///< m, rejette les structures trop grandes (quais, bâtiments)
  double centroid_sigma_floor{0.22};  ///< m, incertitude minimale du centroïde
  /// Remplace le centroïde des objets de la taille d\'un véhicule par le centre d\'une boîte
  /// ajustée.
  bool fit_box{false};
};

/// @brief Clustering euclidien sur grille de hachage (voisinage 3x3x3, cellule = tolérance).
class EuclideanClusterer {
 public:
  explicit EuclideanClusterer(const ClusterParams& params = {}) : params_(params) {}
  /// @param novelty facultatif, un jugement de la carte d'espace libre par point
  std::vector<LidarDetection> cluster(const std::vector<PointXYZI>& points,
                                      const std::vector<Novelty>* novelty = nullptr) const;

 private:
  LidarDetection describe(const std::vector<PointXYZI>& points,
                          const std::vector<int>& members) const;

  ClusterParams params_;
};

}  // namespace perception::lidar
