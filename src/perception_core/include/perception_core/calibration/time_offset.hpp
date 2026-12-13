/// @file time_offset.hpp
/// @brief Estimation du décalage temporel entre deux capteurs.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::calib {

/// Série temporelle (temps, valeur), triée par temps.
using TimeSeries = std::vector<std::pair<Time, double>>;

struct TimeOffset {
  double offset_s{0};      ///< tau tel que b(t + tau) ≈ a(t)
  double rms_residual{0};  ///< écart résiduel après alignement
};

/// @brief Aligne deux observations d'un même signal (ex. distance d'une cible).
///
/// Recherche sur grille dans [-max_offset, max_offset], puis raffinement parabolique
/// autour du minimum. `b` est interpolé linéairement aux instants de `a`.
std::optional<TimeOffset> estimateTimeOffset(const TimeSeries& a, const TimeSeries& b,
                                             double max_offset_s, double step_s);

}  // namespace perception::calib
