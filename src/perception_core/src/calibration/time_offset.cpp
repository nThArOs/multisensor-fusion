/// @file time_offset.cpp
#include "perception_core/calibration/time_offset.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "perception_core/sync/timed_buffer.hpp"

namespace perception::calib {
namespace {

std::optional<double> sample(const TimeSeries& series, Time t) {
  if (series.size() < 2 || t < series.front().first || t > series.back().first) {
    return std::nullopt;
  }
  auto hi = std::lower_bound(series.begin(), series.end(), t,
                             [](const auto& e, Time v) { return e.first < v; });
  if (hi == series.begin()) return hi->second;
  const auto lo = std::prev(hi);
  const double dt = hi->first - lo->first;
  return sync::lerp(lo->second, hi->second, dt > 1e-12 ? (t - lo->first) / dt : 0.0);
}

/// Écart quadratique moyen entre a(t) et b(t + tau) ; infini si recouvrement insuffisant.
double alignmentCost(const TimeSeries& a, const TimeSeries& b, double tau) {
  double sum_sq = 0;
  std::size_t n = 0;
  for (const auto& [t, va] : a) {
    if (const auto vb = sample(b, t + tau)) {
      sum_sq += (*vb - va) * (*vb - va);
      ++n;
    }
  }
  const std::size_t min_overlap = std::max<std::size_t>(5, a.size() / 2);
  return n >= min_overlap ? sum_sq / static_cast<double>(n)
                          : std::numeric_limits<double>::infinity();
}

}  // namespace

std::optional<TimeOffset> estimateTimeOffset(const TimeSeries& a, const TimeSeries& b,
                                             double max_offset_s, double step_s) {
  if (a.size() < 5 || b.size() < 2 || step_s <= 0) return std::nullopt;

  const int n_steps = static_cast<int>(std::floor(max_offset_s / step_s));
  std::vector<double> costs;
  for (int k = -n_steps; k <= n_steps; ++k) costs.push_back(alignmentCost(a, b, k * step_s));

  const auto best = std::min_element(costs.begin(), costs.end());
  if (!std::isfinite(*best)) return std::nullopt;
  const auto i = static_cast<std::size_t>(std::distance(costs.begin(), best));
  double tau = (static_cast<int>(i) - n_steps) * step_s;

  // Raffinement parabolique sur les trois points autour du minimum.
  if (i > 0 && i + 1 < costs.size() && std::isfinite(costs[i - 1]) && std::isfinite(costs[i + 1])) {
    const double c0 = costs[i - 1], c1 = costs[i], c2 = costs[i + 1];
    const double curvature = c0 - 2 * c1 + c2;
    if (std::abs(curvature) > 1e-15) tau += 0.5 * step_s * (c0 - c2) / curvature;
  }
  return TimeOffset{tau, std::sqrt(*best)};
}

}  // namespace perception::calib
