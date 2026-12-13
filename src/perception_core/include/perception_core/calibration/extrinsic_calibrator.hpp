/// @file extrinsic_calibrator.hpp
/// @brief Calibration extrinsèque entre deux capteurs 3D à partir des cibles de la scène.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "perception_core/calibration/rigid_registration.hpp"

namespace perception::calib {

struct ExtrinsicCalibratorOptions {
  double gating_radius{2.0};     ///< m, rayon d'association initial
  double ambiguity_ratio{2.0};   ///< le 2e candidat doit être au moins 2x plus loin
  double inlier_threshold{0.3};  ///< m, seuil RANSAC
  int max_iterations{10};        ///< alternances association / estimation
};

/// @brief Estime `b_T_a` à partir de scans simultanés des capteurs A et B (sans mire).
///
/// Chaque scan apporte des cibles vues par les deux capteurs. La résolution alterne,
/// à la manière d'ICP :
///  1. association plus-proche-voisin mutuelle et non ambiguë, avec l'estimation courante ;
///  2. recalage Umeyama + RANSAC ;
///  3. resserrement du rayon d'association.
/// Une estimation initiale grossière (mètre ruban) suffit donc.
class ExtrinsicCalibrator {
 public:
  ExtrinsicCalibrator(const Pose& initial_b_T_a, const ExtrinsicCalibratorOptions& options = {});

  /// @return nombre de paires associées pour ce scan avec l'estimation initiale.
  std::size_t addScan(const std::vector<Vec3>& points_a, const std::vector<Vec3>& points_b);

  /// @brief Lance l'estimation sur tous les scans accumulés.
  std::optional<RigidFit> solve();

  /// @brief Nombre de paires associées lors de la dernière passe.
  std::size_t numPairs() const { return src_.size(); }
  std::size_t numScans() const { return scans_.size(); }

 private:
  using Scan = std::pair<std::vector<Vec3>, std::vector<Vec3>>;

  std::size_t associate(const Scan& scan, const Pose& guess, double gate);
  void associateAll(const Pose& guess, double gate);

  Pose initial_guess_;
  ExtrinsicCalibratorOptions options_;
  std::vector<Scan> scans_;
  std::vector<Vec3> src_, dst_;  ///< paires associées (A, B)
};

}  // namespace perception::calib
