/// @file timed_buffer.hpp
/// @brief Historique horodaté générique, à fenêtre glissante.
#pragma once

#include <algorithm>
#include <deque>
#include <optional>
#include <utility>

#include "perception_core/common/types.hpp"

namespace perception::sync {

/// @brief Historique d'échantillons triés par date, de durée maximale fixée.
///
/// Les insertions légèrement désordonnées sont tolérées (insertion triée). Un échantillon plus
/// vieux que le plus récent de plus de `reset_jump_s` signale un recul de l'horloge (rejeu en
/// boucle, simulation relancée, resynchronisation) : l'historique est vidé, sans quoi les
/// échantillons « futurs » le bloqueraient.
/// @tparam T type de l'échantillon (copiable).
template <class T>
class TimedBuffer {
 public:
  using Entry = std::pair<Time, T>;

  explicit TimedBuffer(double max_age_s = 5.0, double reset_jump_s = 1.0)
      : max_age_(max_age_s), reset_jump_(std::min(reset_jump_s, max_age_s)) {}

  /// @brief Ajoute un échantillon et purge ceux plus vieux que la fenêtre.
  void push(Time t, T value) {
    if (!data_.empty() && t < data_.back().first - reset_jump_) data_.clear();
    if (data_.empty() || t >= data_.back().first) {
      data_.emplace_back(t, std::move(value));
    } else {
      auto it = std::upper_bound(data_.begin(), data_.end(), t,
                                 [](Time v, const Entry& e) { return v < e.first; });
      data_.emplace(it, t, std::move(value));
    }
    while (data_.back().first - data_.front().first > max_age_) data_.pop_front();
  }

  /// @brief Échantillons encadrant `t` (premier <= t <= second), s'ils existent.
  std::optional<std::pair<const Entry*, const Entry*>> bracket(Time t) const {
    if (data_.size() < 2 || t < data_.front().first || t > data_.back().first) {
      return std::nullopt;
    }
    auto hi = std::lower_bound(data_.begin(), data_.end(), t,
                               [](const Entry& e, Time v) { return e.first < v; });
    if (hi == data_.begin()) ++hi;
    return std::make_pair(&*std::prev(hi), &*hi);
  }

  /// @brief Valeur interpolée à `t` (pas d'extrapolation).
  /// @param lerp fonction `T(const T& a, const T& b, double alpha)`.
  template <class Lerp>
  std::optional<T> interpolate(Time t, Lerp&& lerp) const {
    if (data_.size() == 1 && data_.front().first == t) return data_.front().second;
    const auto br = bracket(t);
    if (!br) return std::nullopt;
    const auto& [lo, hi] = *br;
    const double dt = hi->first - lo->first;
    const double alpha = dt > 1e-12 ? (t - lo->first) / dt : 0.0;
    return lerp(lo->second, hi->second, alpha);
  }

  const Entry* latest() const { return data_.empty() ? nullptr : &data_.back(); }
  const std::deque<Entry>& entries() const { return data_; }
  bool empty() const { return data_.empty(); }
  std::size_t size() const { return data_.size(); }
  void clear() { data_.clear(); }

 private:
  double max_age_;
  double reset_jump_;
  std::deque<Entry> data_;
};

/// @brief Interpolation linéaire de deux valeurs vectorielles.
template <class V>
V lerp(const V& a, const V& b, double alpha) {
  return (1.0 - alpha) * a + alpha * b;
}

}  // namespace perception::sync
