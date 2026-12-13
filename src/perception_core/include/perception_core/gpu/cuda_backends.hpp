/// @file cuda_backends.hpp
/// @brief Fabriques des implémentations CUDA.
///
/// Les types CUDA restent confinés dans les fichiers .cu : ce header ne dépend
/// que des interfaces. Sans CUDA, les fabriques renvoient nullptr.
#pragma once

#include <memory>

#include "perception_core/lidar/preprocessor.hpp"
#include "perception_core/thermal/threshold_backend.hpp"

namespace perception::gpu {

std::unique_ptr<lidar::PointCloudPreprocessor> makeCudaPreprocessor(
    const lidar::PreprocessParams& params);

std::unique_ptr<thermal::ThresholdBackend> makeCudaThresholdBackend();

}  // namespace perception::gpu
