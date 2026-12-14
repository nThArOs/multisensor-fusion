/// @file cuda_preprocessor.cu
/// @brief Prétraitement lidar sur GPU.
///
/// 1. un kernel fusionné : filtre distance -> transformation -> filtre hauteur -> clé de voxel ;
/// 2. tri des points par clé (thrust::sort_by_key) ;
/// 3. réduction segmentée (reduce_by_key) : somme et compte par voxel.
/// Pas de table de hachage ni d'atomics : résultat déterministe, identique au CPU.
#include <thrust/execution_policy.h>
#include <thrust/functional.h>
#include <thrust/iterator/constant_iterator.h>
#include <thrust/reduce.h>
#include <thrust/sort.h>

#include <vector>

#include "device_buffer.cuh"
#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/gpu/fallback.hpp"
#include "perception_core/lidar/cpu_preprocessor.hpp"
#include "perception_core/lidar/voxel_key.hpp"

namespace perception::gpu {
namespace {

static_assert(sizeof(PointXYZI) == sizeof(float4), "PointXYZI doit occuper 16 octets");

constexpr int kBlockSize = 256;

/// Paramètres passés par valeur au kernel (mémoire constante implicite).
struct KernelParams {
  float rotation[9];
  float translation[3];
  float min_range2, max_range2, min_z, max_z, inv_voxel;
  bool voxelize;
};

__global__ void transformFilterKernel(const float4* __restrict__ in, int n, KernelParams kp,
                                      float4* __restrict__ out, long long* __restrict__ keys) {
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n) return;

  const float4 p = in[i];
  float4 q = make_float4(0.f, 0.f, 0.f, p.w);
  long long key = lidar::kInvalidVoxelKey;

  const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
  if (isfinite(r2) && r2 >= kp.min_range2 && r2 <= kp.max_range2) {
    const float* r = kp.rotation;
    q.x = r[0] * p.x + r[1] * p.y + r[2] * p.z + kp.translation[0];
    q.y = r[3] * p.x + r[4] * p.y + r[5] * p.z + kp.translation[1];
    q.z = r[6] * p.x + r[7] * p.y + r[8] * p.z + kp.translation[2];
    if (q.z >= kp.min_z && q.z <= kp.max_z) {
      // Sans voxel grid, la clé est l'indice du point : aucun regroupement.
      key = kp.voxelize ? lidar::voxelKey(static_cast<long long>(floorf(q.x * kp.inv_voxel)),
                                          static_cast<long long>(floorf(q.y * kp.inv_voxel)),
                                          static_cast<long long>(floorf(q.z * kp.inv_voxel)))
                        : i;
    }
  }
  out[i] = q;
  keys[i] = key;
}

struct Float4Sum {
  __host__ __device__ float4 operator()(const float4& a, const float4& b) const {
    return make_float4(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w);
  }
};

class CudaPreprocessor final : public lidar::PointCloudPreprocessor {
 public:
  explicit CudaPreprocessor(const lidar::PreprocessParams& params) : params_(params) {}

  std::string backend() const override { return "cuda"; }

  std::vector<PointXYZI> process(const std::vector<PointXYZI>& cloud,
                                 const Pose& out_T_sensor) override {
    const int n = static_cast<int>(cloud.size());
    if (n == 0) return {};
    reserve(n);

    check(cudaMemcpyAsync(input_.data(), cloud.data(), n * sizeof(float4), cudaMemcpyHostToDevice,
                          stream_.get()),
          "copie hôte -> GPU");
    transformFilterKernel<<<gridSize(n, kBlockSize), kBlockSize, 0, stream_.get()>>>(
        input_.data(), n, kernelParams(out_T_sensor), points_.data(), keys_.data());
    check(cudaGetLastError(), "transformFilterKernel");

    // Tri + réduction segmentée : les points d'un même voxel deviennent contigus puis sommés.
    const auto policy = thrust::cuda::par.on(stream_.get());
    thrust::sort_by_key(policy, keys_.data(), keys_.data() + n, points_.data());
    const auto ends = thrust::reduce_by_key(policy, keys_.data(), keys_.data() + n, points_.data(),
                                            unique_keys_.data(), sums_.data(),
                                            thrust::equal_to<long long>(), Float4Sum());
    const int num_voxels = static_cast<int>(ends.first - unique_keys_.data());
    thrust::reduce_by_key(policy, keys_.data(), keys_.data() + n, thrust::constant_iterator<int>(1),
                          unique_keys_.data(), counts_.data());

    return download(num_voxels);
  }

 private:
  void reserve(int n) {
    input_.reserve(n);
    points_.reserve(n);
    keys_.reserve(n);
    unique_keys_.reserve(n);
    sums_.reserve(n);
    counts_.reserve(n);
  }

  KernelParams kernelParams(const Pose& out_T_sensor) const {
    KernelParams kp{};
    const Eigen::Matrix3f r = out_T_sensor.linear().cast<float>();
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) kp.rotation[row * 3 + col] = r(row, col);
    const Eigen::Vector3f t = out_T_sensor.translation().cast<float>();
    for (int k = 0; k < 3; ++k) kp.translation[k] = t(k);
    kp.min_range2 = static_cast<float>(params_.min_range * params_.min_range);
    kp.max_range2 = static_cast<float>(params_.max_range * params_.max_range);
    kp.min_z = static_cast<float>(params_.min_z);
    kp.max_z = static_cast<float>(params_.max_z);
    kp.voxelize = params_.voxel_size > 0;
    kp.inv_voxel = kp.voxelize ? static_cast<float>(1.0 / params_.voxel_size) : 1.0f;
    return kp;
  }

  std::vector<PointXYZI> download(int num_voxels) {
    host_keys_.resize(num_voxels);
    host_sums_.resize(num_voxels);
    host_counts_.resize(num_voxels);
    const auto copy = [this](auto* dst, const auto* src, std::size_t bytes) {
      check(cudaMemcpyAsync(dst, src, bytes, cudaMemcpyDeviceToHost, stream_.get()),
            "copie GPU -> hôte");
    };
    copy(host_keys_.data(), unique_keys_.data(), num_voxels * sizeof(long long));
    copy(host_sums_.data(), sums_.data(), num_voxels * sizeof(float4));
    copy(host_counts_.data(), counts_.data(), num_voxels * sizeof(int));
    stream_.synchronize();

    std::vector<PointXYZI> out;
    out.reserve(num_voxels);
    for (int v = 0; v < num_voxels; ++v) {
      if (host_keys_[v] == lidar::kInvalidVoxelKey) break;  // points rejetés, toujours en dernier
      const float c = static_cast<float>(host_counts_[v]);
      const float4& s = host_sums_[v];
      out.push_back({s.x / c, s.y / c, s.z / c, s.w / c});
    }
    return out;
  }

  lidar::PreprocessParams params_;
  CudaStream stream_;
  DeviceBuffer<float4> input_, points_, sums_;
  DeviceBuffer<long long> keys_, unique_keys_;
  DeviceBuffer<int> counts_;
  std::vector<long long> host_keys_;
  std::vector<float4> host_sums_;
  std::vector<int> host_counts_;
};

}  // namespace

std::unique_ptr<lidar::PointCloudPreprocessor> makeCudaPreprocessor(
    const lidar::PreprocessParams& params) {
  if (!isAvailable()) return nullptr;
  std::unique_ptr<lidar::PointCloudPreprocessor> cuda;
  try {
    cuda = std::make_unique<CudaPreprocessor>(params);
  } catch (const std::exception& e) {
    std::cerr << "perception_core : initialisation CUDA impossible : " << e.what() << std::endl;
  }
  return std::make_unique<FallbackPreprocessor>(std::move(cuda),
                                                std::make_unique<lidar::CpuPreprocessor>(params));
}

}  // namespace perception::gpu
