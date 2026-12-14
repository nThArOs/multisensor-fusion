/// @file cuda_threshold.cu
/// @brief Seuillage adaptatif d'image infrarouge sur GPU (réductions + kernel de masque).
#include <thrust/execution_policy.h>
#include <thrust/functional.h>
#include <thrust/reduce.h>
#include <thrust/transform_reduce.h>

#include <algorithm>
#include <cmath>

#include "device_buffer.cuh"
#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/gpu/fallback.hpp"

namespace perception::gpu {
namespace {

constexpr int kBlockSize = 256;

__global__ void thresholdKernel(const float* __restrict__ image, int n, float threshold,
                                std::uint8_t* __restrict__ mask) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < n) mask[i] = image[i] > threshold ? 1 : 0;
}

struct Square {
  __host__ __device__ double operator()(float v) const { return static_cast<double>(v) * v; }
};

class CudaThresholdBackend final : public thermal::ThresholdBackend {
 public:
  std::string name() const override { return "cuda"; }

  float apply(const float* image, int n, float sigma_k, float min_abs,
              std::uint8_t* mask_out) override {
    image_.reserve(n);
    mask_.reserve(n);
    check(cudaMemcpyAsync(image_.data(), image, n * sizeof(float), cudaMemcpyHostToDevice,
                          stream_.get()),
          "copie image");

    // Moyenne et écart-type par deux réductions en double précision.
    const auto policy = thrust::cuda::par.on(stream_.get());
    const float* first = image_.data();
    const double sum = thrust::reduce(policy, first, first + n, 0.0, thrust::plus<double>());
    const double sum_sq =
        thrust::transform_reduce(policy, first, first + n, Square(), 0.0, thrust::plus<double>());
    const double mean = sum / n;
    const double stddev = std::sqrt(std::max(0.0, sum_sq / n - mean * mean));
    const float threshold = std::max(min_abs, static_cast<float>(mean + sigma_k * stddev));

    thresholdKernel<<<gridSize(n, kBlockSize), kBlockSize, 0, stream_.get()>>>(
        image_.data(), n, threshold, mask_.data());
    check(cudaGetLastError(), "thresholdKernel");
    check(cudaMemcpyAsync(mask_out, mask_.data(), n, cudaMemcpyDeviceToHost, stream_.get()),
          "copie masque");
    stream_.synchronize();
    return threshold;
  }

 private:
  CudaStream stream_;
  DeviceBuffer<float> image_;
  DeviceBuffer<std::uint8_t> mask_;
};

}  // namespace

std::unique_ptr<thermal::ThresholdBackend> makeCudaThresholdBackend() {
  if (!isAvailable()) return nullptr;
  std::unique_ptr<thermal::ThresholdBackend> cuda;
  try {
    cuda = std::make_unique<CudaThresholdBackend>();
  } catch (const std::exception& e) {
    std::cerr << "perception_core : initialisation CUDA impossible : " << e.what() << std::endl;
  }
  return std::make_unique<FallbackThreshold>(std::move(cuda),
                                             std::make_unique<thermal::CpuThresholdBackend>());
}

}  // namespace perception::gpu
