/// @file threshold_backend.cpp
#include "perception_core/thermal/threshold_backend.hpp"

#include <algorithm>
#include <cmath>

#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"

namespace perception::thermal {

float CpuThresholdBackend::apply(const float* image, int num_pixels, float sigma_k, float min_abs,
                                 std::uint8_t* mask_out) {
  double sum = 0, sum_sq = 0;
  for (int i = 0; i < num_pixels; ++i) {
    sum += image[i];
    sum_sq += static_cast<double>(image[i]) * image[i];
  }
  const double mean = sum / num_pixels;
  const double stddev = std::sqrt(std::max(0.0, sum_sq / num_pixels - mean * mean));
  const float threshold = std::max(min_abs, static_cast<float>(mean + sigma_k * stddev));
  for (int i = 0; i < num_pixels; ++i) mask_out[i] = image[i] > threshold ? 1 : 0;
  return threshold;
}

std::unique_ptr<ThresholdBackend> makeThresholdBackend(ComputeBackend backend) {
  if (backend != ComputeBackend::Cpu && gpu::isAvailable()) {
    if (auto cuda = gpu::makeCudaThresholdBackend()) return cuda;
  }
  return std::make_unique<CpuThresholdBackend>();
}

}  // namespace perception::thermal
