/// @file bench_preprocess.cpp
/// @brief Banc de mesure du prétraitement lidar, CPU contre CUDA.
///
/// Usage : bench_preprocess [nombre_de_points] [iterations]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "perception_core/gpu/cuda_backends.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/lidar/cpu_preprocessor.hpp"

using namespace perception;

namespace {

/// Nuage aléatoire imitant un lidar 360° (élévation -23° à +17°, portée 0,5 à 120 m).
std::vector<PointXYZI> randomCloud(int n) {
  std::mt19937 rng(0);
  std::uniform_real_distribution<float> az(-3.14159f, 3.14159f), el(-0.4f, 0.3f), r(0.5f, 120.f);
  std::vector<PointXYZI> cloud(n);
  for (auto& p : cloud) {
    const float a = az(rng), e = el(rng), d = r(rng);
    p = {d * std::cos(e) * std::cos(a), d * std::cos(e) * std::sin(a), d * std::sin(e), 1.f};
  }
  return cloud;
}

/// Durée moyenne d'un appel (ms), après un appel de préchauffage.
double benchmark(lidar::PointCloudPreprocessor& pre, const std::vector<PointXYZI>& cloud,
                 const Pose& tf, int iterations, std::size_t& voxels) {
  pre.process(cloud, tf);
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < iterations; ++i) voxels = pre.process(cloud, tf).size();
  const auto t1 = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::milli>(t1 - t0).count() / iterations;
}

}  // namespace

int main(int argc, char** argv) {
  const int n = argc > 1 ? std::atoi(argv[1]) : 131072;  // ~ un scan 128 nappes
  const int iterations = argc > 2 ? std::atoi(argv[2]) : 20;

  const auto cloud = randomCloud(n);
  Pose base_T_lidar = Pose::Identity();
  base_T_lidar.translation() = Vec3(0, 0, 1.8);
  lidar::PreprocessParams params;
  params.voxel_size = 0.2;
  std::printf("%d points, %d iterations, voxel %.2f m\n", n, iterations, params.voxel_size);

  lidar::CpuPreprocessor cpu(params);
  std::size_t cpu_voxels = 0;
  const double cpu_ms = benchmark(cpu, cloud, base_T_lidar, iterations, cpu_voxels);
  std::printf("CPU  : %8.2f ms/scan -> %zu voxels\n", cpu_ms, cpu_voxels);

  if (auto cuda = gpu::makeCudaPreprocessor(params)) {
    std::size_t gpu_voxels = 0;
    const double gpu_ms = benchmark(*cuda, cloud, base_T_lidar, iterations, gpu_voxels);
    std::printf("CUDA : %8.2f ms/scan -> %zu voxels (%s), acceleration x%.1f\n", gpu_ms, gpu_voxels,
                gpu::deviceName().c_str(), cpu_ms / gpu_ms);
  } else {
    std::printf("CUDA : indisponible (%s)\n",
                gpu::compiledWithCuda() ? "aucun GPU detecte" : "compile sans CUDA");
  }
  return 0;
}
