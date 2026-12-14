/// @file lidar_detector.hpp
/// @brief Chaîne complète de détection lidar (pattern Facade).
#pragma once

#include <memory>
#include <optional>

#include "perception_core/lidar/euclidean_clusterer.hpp"
#include "perception_core/lidar/free_space_map.hpp"
#include "perception_core/lidar/ground_segmenter.hpp"
#include "perception_core/lidar/preprocessor.hpp"

namespace perception::lidar {

struct LidarDetectorConfig {
  PreprocessParams preprocess;
  GroundParams ground;
  ClusterParams cluster;
  std::optional<FreeSpaceParams> free_space;  ///< absent : pas de preuve de mouvement lidar
  ComputeBackend backend{ComputeBackend::Auto};
};

/// Statistiques d'un passage, utiles au profilage.
struct LidarDetectorStats {
  std::size_t input_points{0};
  std::size_t voxels{0};
  std::size_t ground_points{0};
  double preprocess_ms{0};
  double segmentation_ms{0};
  double clustering_ms{0};
};

/// @brief Nuage brut -> objets : prétraitement -> retrait du sol -> clustering.
///
/// Façade qui compose les trois étages ; chacun reste utilisable et testable seul.
class LidarDetector {
 public:
  explicit LidarDetector(const LidarDetectorConfig& config);

  /// @param out_T_sensor pose du lidar dans le repère des détections (ex. base_link)
  /// @param world_T_out pose du repère de sortie, nécessaire à la carte d'espace libre
  std::vector<LidarDetection> detect(const std::vector<PointXYZI>& cloud_sensor,
                                     const Pose& out_T_sensor,
                                     const std::optional<Pose>& world_T_out = std::nullopt,
                                     Time stamp = 0);

  const LidarDetectorStats& lastStats() const { return stats_; }
  std::string backend() const { return preprocessor_->backend(); }

 private:
  std::unique_ptr<PointCloudPreprocessor> preprocessor_;
  GroundSegmenter ground_;
  EuclideanClusterer clusterer_;
  std::optional<FreeSpaceMap> free_space_;
  LidarDetectorStats stats_;
};

}  // namespace perception::lidar
