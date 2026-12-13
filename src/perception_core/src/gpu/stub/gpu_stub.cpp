/// @file gpu_stub.cpp
/// @brief Implémentation sans CUDA (PERCEPTION_WITH_CUDA=OFF) : tout bascule sur le CPU.
#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"

namespace perception::gpu {

bool compiledWithCuda() { return false; }
bool isAvailable() { return false; }
std::string deviceName() { return "none"; }

std::unique_ptr<lidar::PointCloudPreprocessor> makeCudaPreprocessor(
    const lidar::PreprocessParams&) {
  return nullptr;
}

std::unique_ptr<thermal::ThresholdBackend> makeCudaThresholdBackend() { return nullptr; }

}  // namespace perception::gpu
