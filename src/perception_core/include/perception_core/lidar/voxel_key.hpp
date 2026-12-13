/// @file voxel_key.hpp
/// @brief Clé de voxel partagée par les implémentations CPU et CUDA.
///
/// Une seule définition, compilée pour l'hôte et le device : les deux backends
/// produisent exactement les mêmes clés, donc le même ordre de sortie.
#pragma once

#include <cstdint>

#if defined(__CUDACC__)
#define PERCEPTION_HOST_DEVICE __host__ __device__
#else
#define PERCEPTION_HOST_DEVICE
#endif

namespace perception::lidar {

/// Clé réservée aux points rejetés : triée en dernier, puis ignorée.
inline constexpr std::int64_t kInvalidVoxelKey = INT64_MAX;

/// @brief Encode des indices de voxel (21 bits signés par axe, ±1 048 576 voxels).
PERCEPTION_HOST_DEVICE inline std::int64_t voxelKey(std::int64_t ix, std::int64_t iy,
                                                    std::int64_t iz) {
  constexpr std::int64_t kOffset = std::int64_t{1} << 20;
  constexpr std::int64_t kMask = (std::int64_t{1} << 21) - 1;
  return (((ix + kOffset) & kMask) << 42) | (((iy + kOffset) & kMask) << 21) |
         ((iz + kOffset) & kMask);
}

}  // namespace perception::lidar
