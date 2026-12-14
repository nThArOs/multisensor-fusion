/// @file lidar_detector.cpp
#include "perception_core/lidar/lidar_detector.hpp"

#include <chrono>

namespace perception::lidar {
namespace {

/// Mesure la durée d'un appel, en millisecondes.
template <class Fn>
auto timed(double& elapsed_ms, Fn&& fn) {
  const auto t0 = std::chrono::steady_clock::now();
  auto result = fn();
  elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return result;
}

}  // namespace

LidarDetector::LidarDetector(const LidarDetectorConfig& config)
    : preprocessor_(makePreprocessor(config.preprocess, config.backend)),
      ground_(config.ground),
      clusterer_(config.cluster) {
  if (config.free_space) free_space_.emplace(*config.free_space);
}

std::vector<LidarDetection> LidarDetector::detect(const std::vector<PointXYZI>& cloud_sensor,
                                                  const Pose& out_T_sensor,
                                                  const std::optional<Pose>& world_T_out,
                                                  Time stamp) {
  stats_ = {};
  stats_.input_points = cloud_sensor.size();

  const auto voxels = timed(stats_.preprocess_ms,
                            [&] { return preprocessor_->process(cloud_sensor, out_T_sensor); });
  const auto segmentation = timed(stats_.segmentation_ms, [&] { return ground_.segment(voxels); });
  stats_.voxels = voxels.size();
  stats_.ground_points = segmentation.num_ground;

  return timed(stats_.clustering_ms, [&] {
    if (!free_space_ || !world_T_out) return clusterer_.cluster(segmentation.obstacles);
    free_space_->integrate(voxels, segmentation.obstacles, out_T_sensor.translation(), *world_T_out,
                           stamp);
    std::vector<Novelty> novelty;
    novelty.reserve(segmentation.obstacles.size());
    for (const auto& p : segmentation.obstacles) {
      novelty.push_back(free_space_->judge(p, *world_T_out, stamp));
    }
    return clusterer_.cluster(segmentation.obstacles, &novelty);
  });
}

}  // namespace perception::lidar
