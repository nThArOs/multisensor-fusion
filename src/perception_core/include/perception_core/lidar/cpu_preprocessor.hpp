/// @file cpu_preprocessor.hpp
/// @brief Implémentation CPU du prétraitement lidar.
#pragma once

#include "perception_core/lidar/preprocessor.hpp"

namespace perception::lidar {

/// @brief Voxel grid par table de hachage, sortie triée par clé de voxel.
class CpuPreprocessor final : public PointCloudPreprocessor {
 public:
  explicit CpuPreprocessor(const PreprocessParams& params) : params_(params) {}

  std::vector<PointXYZI> process(const std::vector<PointXYZI>& cloud_sensor,
                                 const Pose& out_T_sensor) override;
  std::string backend() const override { return "cpu"; }

 private:
  PreprocessParams params_;
};

}  // namespace perception::lidar
