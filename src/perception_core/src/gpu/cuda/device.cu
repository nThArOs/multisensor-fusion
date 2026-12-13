/// @file device.cu
#include <cuda_runtime.h>

#include "perception_core/gpu/device.hpp"

namespace perception::gpu {

bool compiledWithCuda() { return true; }

bool isAvailable() {
  int count = 0;
  return cudaGetDeviceCount(&count) == cudaSuccess && count > 0;
}

std::string deviceName() {
  if (!isAvailable()) return "none";
  cudaDeviceProp prop{};
  cudaGetDeviceProperties(&prop, 0);
  return prop.name;
}

}  // namespace perception::gpu
