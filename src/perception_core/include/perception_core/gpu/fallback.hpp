/// @file fallback.hpp
/// @brief Repli sur le CPU quand un backend GPU lève une erreur en cours d'exécution.
///
/// Une exception CUDA non rattrapée tue le process, donc tout le conteneur de composants. Le repli
/// est définitif : après une erreur GPU, le contexte CUDA n'est plus fiable.
#pragma once

#include <exception>
#include <iostream>
#include <memory>
#include <utility>
#include <vector>

#include "perception_core/lidar/preprocessor.hpp"
#include "perception_core/thermal/threshold_backend.hpp"

namespace perception::gpu {

/// Nom rapporté par `backend()` / `name()` après un repli : le service est dégradé.
inline constexpr const char* kFallbackBackendName = "cpu-fallback";

namespace detail {

/// Exécute `call` sur `primary` ; à la première exception, l'abandonne pour `fallback`.
template <class Backend, class Call>
auto runWithFallback(std::unique_ptr<Backend>& primary, Backend& fallback, Call&& call) {
  if (primary) {
    try {
      return call(*primary);
    } catch (const std::exception& e) {
      std::cerr << "perception_core : erreur GPU, repli définitif sur le CPU : " << e.what()
                << std::endl;
      primary.reset();
    }
  }
  return call(fallback);
}

}  // namespace detail

class FallbackPreprocessor final : public lidar::PointCloudPreprocessor {
 public:
  /// @param primary nul si le backend GPU n'a pas pu être créé
  FallbackPreprocessor(std::unique_ptr<lidar::PointCloudPreprocessor> primary,
                       std::unique_ptr<lidar::PointCloudPreprocessor> fallback)
      : primary_(std::move(primary)), fallback_(std::move(fallback)) {}

  std::vector<PointXYZI> process(const std::vector<PointXYZI>& cloud_sensor,
                                 const Pose& out_T_sensor) override {
    return detail::runWithFallback(primary_, *fallback_, [&](lidar::PointCloudPreprocessor& p) {
      return p.process(cloud_sensor, out_T_sensor);
    });
  }
  std::string backend() const override {
    return primary_ ? primary_->backend() : kFallbackBackendName;
  }

 private:
  std::unique_ptr<lidar::PointCloudPreprocessor> primary_, fallback_;
};

class FallbackThreshold final : public thermal::ThresholdBackend {
 public:
  FallbackThreshold(std::unique_ptr<thermal::ThresholdBackend> primary,
                    std::unique_ptr<thermal::ThresholdBackend> fallback)
      : primary_(std::move(primary)), fallback_(std::move(fallback)) {}

  float apply(const float* image, int num_pixels, float sigma_k, float min_abs,
              std::uint8_t* mask_out) override {
    return detail::runWithFallback(primary_, *fallback_, [&](thermal::ThresholdBackend& t) {
      return t.apply(image, num_pixels, sigma_k, min_abs, mask_out);
    });
  }
  std::string name() const override { return primary_ ? primary_->name() : kFallbackBackendName; }

 private:
  std::unique_ptr<thermal::ThresholdBackend> primary_, fallback_;
};

}  // namespace perception::gpu
