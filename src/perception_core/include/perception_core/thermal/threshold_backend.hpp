/// @file threshold_backend.hpp
/// @brief Seuillage adaptatif d'une image infrarouge (interface Strategy + fabrique).
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "perception_core/common/compute_backend.hpp"

namespace perception::thermal {

/// @brief Calcule seuil = max(min_abs, moyenne + k·écart-type) et le masque binaire.
class ThresholdBackend {
 public:
  virtual ~ThresholdBackend() = default;

  /// @param image      `num_pixels` valeurs (température ou intensité)
  /// @param mask_out   `num_pixels` octets : 1 = pixel au-dessus du seuil
  /// @return le seuil appliqué
  virtual float apply(const float* image, int num_pixels, float sigma_k, float min_abs,
                      std::uint8_t* mask_out) = 0;

  virtual std::string name() const = 0;
};

/// @brief Implémentation de référence sur CPU.
class CpuThresholdBackend final : public ThresholdBackend {
 public:
  float apply(const float* image, int num_pixels, float sigma_k, float min_abs,
              std::uint8_t* mask_out) override;
  std::string name() const override { return "cpu"; }
};

/// @brief Fabrique : CUDA si demandé (ou Auto) et disponible, sinon CPU.
std::unique_ptr<ThresholdBackend> makeThresholdBackend(ComputeBackend backend);

}  // namespace perception::thermal
