/// @file hotspot_detector.hpp
/// @brief Détection de points chauds dans une image infrarouge -> gisement / site.
#pragma once

#include <memory>
#include <vector>

#include "perception_core/calibration/pinhole_camera.hpp"
#include "perception_core/common/sensor_data.hpp"
#include "perception_core/thermal/threshold_backend.hpp"

namespace perception::thermal {

struct HotspotParams {
  float sigma_k{4.0f};  ///< seuil = moyenne + k·écart-type
  float min_abs{0.0f};  ///< seuil absolu minimal (ex. en kelvins)
  int min_area_px{4};   ///< rejette le bruit ponctuel
  int max_area_px{50000};
  ComputeBackend backend{ComputeBackend::Auto};
};

/// @brief Seuillage (CPU/CUDA) + composantes 8-connexes + centroïde pondéré,
///        puis conversion pixel -> direction avec le modèle de caméra.
class HotspotDetector {
 public:
  HotspotDetector(const HotspotParams& params, const calib::PinholeCamera& camera);

  /// @param image `width * height` valeurs, ligne par ligne
  std::vector<BearingDetection> detect(const float* image, int width, int height);

  std::string backend() const { return threshold_->name(); }
  float lastThreshold() const { return last_threshold_; }
  const calib::PinholeCamera& camera() const { return camera_; }

 private:
  /// Parcourt la composante connexe contenant `seed` et renvoie sa détection.
  BearingDetection extractBlob(const float* image, int width, int height, int seed,
                               std::vector<int>& stack);

  HotspotParams params_;
  calib::PinholeCamera camera_;
  std::unique_ptr<ThresholdBackend> threshold_;
  std::vector<std::uint8_t> mask_;
  float last_threshold_{0};
};

}  // namespace perception::thermal
