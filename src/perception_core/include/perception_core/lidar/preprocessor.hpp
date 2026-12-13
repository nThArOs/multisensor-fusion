/// @file preprocessor.hpp
/// @brief Prétraitement d'un nuage lidar (interface Strategy + fabrique).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "perception_core/common/compute_backend.hpp"
#include "perception_core/common/sensor_data.hpp"

namespace perception::lidar {

struct PreprocessParams {
  double min_range{1.0};    ///< m, mesuré dans le repère capteur (rejette le porteur)
  double max_range{150.0};  ///< m
  double min_z{-10.0};      ///< m, dans le repère de sortie
  double max_z{20.0};       ///< m
  double voxel_size{0.2};   ///< m ; 0 désactive le sous-échantillonnage
};

/// @brief Transforme le nuage dans le repère de sortie, filtre distance et hauteur,
///        puis sous-échantillonne par voxel (moyenne des points de chaque voxel).
///
/// Pattern Strategy : une implémentation CPU et une implémentation CUDA, de sortie
/// identique (voxels triés par clé).
class PointCloudPreprocessor {
 public:
  virtual ~PointCloudPreprocessor() = default;

  /// @param cloud_sensor nuage dans le repère du capteur
  /// @param out_T_sensor pose du capteur dans le repère de sortie (ex. base_link)
  virtual std::vector<PointXYZI> process(const std::vector<PointXYZI>& cloud_sensor,
                                         const Pose& out_T_sensor) = 0;

  /// @brief Nom du backend effectivement utilisé ("cpu" ou "cuda").
  virtual std::string backend() const = 0;
};

/// @brief Fabrique : CUDA si demandé (ou Auto) et disponible, sinon CPU.
std::unique_ptr<PointCloudPreprocessor> makePreprocessor(const PreprocessParams& params,
                                                         ComputeBackend backend);

}  // namespace perception::lidar
