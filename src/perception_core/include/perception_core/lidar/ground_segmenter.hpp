/// @file ground_segmenter.hpp
/// @brief Séparation sol (ou surface de l'eau) / obstacles par RANSAC de plan.
#pragma once

#include <vector>

#include "perception_core/common/sensor_data.hpp"

namespace perception::lidar {

struct GroundParams {
  double distance_threshold{0.15};  ///< m, distance max au plan pour un point de sol
  double max_tilt_deg{15.0};        ///< inclinaison max du plan par rapport à l'horizontale
  int iterations{200};
  unsigned seed{7};
};

struct GroundSegmentation {
  std::vector<PointXYZI> obstacles;
  Eigen::Vector4d plane{0, 0, 1, 0};  ///< (n, d) avec n·p + d = 0, n vers le haut
  std::size_t num_ground{0};
};

/// @brief Cherche le plan quasi horizontal le plus peuplé et retire ses points.
class GroundSegmenter {
 public:
  explicit GroundSegmenter(const GroundParams& params = {}) : params_(params) {}
  GroundSegmentation segment(const std::vector<PointXYZI>& points) const;

 private:
  GroundParams params_;
};

}  // namespace perception::lidar
