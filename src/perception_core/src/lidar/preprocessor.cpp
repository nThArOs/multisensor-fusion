/// @file preprocessor.cpp
/// @brief Fabrique des préprocesseurs lidar.
#include "perception_core/lidar/preprocessor.hpp"

#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/lidar/cpu_preprocessor.hpp"

namespace perception::lidar {

std::unique_ptr<PointCloudPreprocessor> makePreprocessor(const PreprocessParams& params,
                                                         ComputeBackend backend) {
  if (backend != ComputeBackend::Cpu && gpu::isAvailable()) {
    if (auto cuda = gpu::makeCudaPreprocessor(params)) return cuda;
  }
  return std::make_unique<CpuPreprocessor>(params);
}

}  // namespace perception::lidar
