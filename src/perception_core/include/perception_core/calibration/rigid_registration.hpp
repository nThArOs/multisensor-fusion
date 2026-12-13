/// @file rigid_registration.hpp
/// @brief Recalage rigide 3D-3D : moindres carrés (Umeyama) et version robuste (RANSAC).
#pragma once

#include <optional>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::calib {

/// Résultat d'un recalage : `dst ≈ transform * src`.
struct RigidFit {
  Pose transform{Pose::Identity()};
  double rmse{0};  ///< m, sur les points retenus
  std::size_t num_inliers{0};
};

/// @brief Recalage au sens des moindres carrés (Umeyama, sans facteur d'échelle).
/// @return nullopt si moins de 3 points ou points quasi colinéaires.
std::optional<RigidFit> fitRigid(const std::vector<Vec3>& src, const std::vector<Vec3>& dst);

struct RansacOptions {
  double inlier_threshold{0.1};  ///< m
  int iterations{500};
  unsigned seed{42};
};

/// @brief Recalage robuste aux mauvaises associations, affiné sur les inliers.
std::optional<RigidFit> fitRigidRansac(const std::vector<Vec3>& src, const std::vector<Vec3>& dst,
                                       const RansacOptions& options = {});

}  // namespace perception::calib
