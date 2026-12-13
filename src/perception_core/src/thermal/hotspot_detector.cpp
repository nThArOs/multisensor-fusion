/// @file hotspot_detector.cpp
#include "perception_core/thermal/hotspot_detector.hpp"

#include <algorithm>

#include "perception_core/common/geometry.hpp"

namespace perception::thermal {
namespace {

/// États du masque pendant l'étiquetage.
constexpr std::uint8_t kBackground = 0;
constexpr std::uint8_t kHot = 1;
constexpr std::uint8_t kVisited = 2;

}  // namespace

HotspotDetector::HotspotDetector(const HotspotParams& params, const calib::PinholeCamera& camera)
    : params_(params), camera_(camera), threshold_(makeThresholdBackend(params.backend)) {}

std::vector<BearingDetection> HotspotDetector::detect(const float* image, int width, int height) {
  std::vector<BearingDetection> detections;
  const int n = width * height;
  if (n <= 0) return detections;

  mask_.assign(n, kBackground);
  last_threshold_ = threshold_->apply(image, n, params_.sigma_k, params_.min_abs, mask_.data());

  std::vector<int> stack;
  for (int seed = 0; seed < n; ++seed) {
    if (mask_[seed] != kHot) continue;
    const BearingDetection blob = extractBlob(image, width, height, seed, stack);
    if (blob.area_px >= params_.min_area_px && blob.area_px <= params_.max_area_px) {
      detections.push_back(blob);
    }
  }
  return detections;
}

BearingDetection HotspotDetector::extractBlob(const float* image, int width, int height, int seed,
                                              std::vector<int>& stack) {
  double weight_sum = 0, u_sum = 0, v_sum = 0, peak = 0;
  int area = 0;

  mask_[seed] = kVisited;
  stack.assign(1, seed);
  while (!stack.empty()) {
    const int idx = stack.back();
    stack.pop_back();
    const int u = idx % width, v = idx / width;

    // Centroïde pondéré par l'excès de température : plus robuste que le centre du blob.
    const double w = std::max(1e-6, static_cast<double>(image[idx] - last_threshold_));
    weight_sum += w;
    u_sum += w * (u + 0.5);
    v_sum += w * (v + 0.5);
    peak = std::max(peak, static_cast<double>(image[idx]));
    ++area;

    for (int dv = -1; dv <= 1; ++dv) {
      for (int du = -1; du <= 1; ++du) {
        const int uu = u + du, vv = v + dv;
        if (uu < 0 || vv < 0 || uu >= width || vv >= height) continue;
        const int j = vv * width + uu;
        if (mask_[j] == kHot) {
          mask_[j] = kVisited;
          stack.push_back(j);
        }
      }
    }
  }

  BearingDetection det;
  det.pixel = Vec2(u_sum / weight_sum, v_sum / weight_sum);
  const Vec3 direction = cartesianToSpherical(camera_.bearing(det.pixel));
  det.azimuth = direction(1);
  det.elevation = direction(2);
  det.peak_value = peak;
  det.area_px = area;
  return det;
}

}  // namespace perception::thermal
