/// @file reorder_buffer.hpp
/// @brief File de remise en ordre chronologique de mesures asynchrones.
#pragma once

#include <cstdint>
#include <queue>
#include <utility>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::sync {

/// @brief Libère les mesures dans l'ordre de leur horodatage capteur.
///
/// Les capteurs ont des latences différentes : une mesure n'est libérée que lorsque
/// toutes les mesures plus anciennes ont eu le temps d'arriver (fenêtre de latence).
/// Une mesure qui arrive après la libération d'une mesure plus récente est rejetée,
/// ce qui garantit au pisteur un flux strictement chronologique.
///
/// L'horloge de l'appelant (`observeClock`, `popReady`) protège la file : un recul de plus de
/// `reset_jump_s` la vide (sinon tout serait « trop tard » à jamais), et un horodatage en avance
/// de plus de `max_future_s` est rejeté (il rendrait tous les suivants trop tardifs).
/// Elle contient au plus `max_pending` scans ; au-delà, le plus ancien est abandonné.
/// @tparam T charge utile (message, scan…).
template <class T>
class ReorderBuffer {
 public:
  explicit ReorderBuffer(double latency_window_s, double max_future_s = 1.0,
                         std::size_t max_pending = 256, double reset_jump_s = 1.0)
      : window_(latency_window_s),
        max_future_(max_future_s),
        max_pending_(max_pending),
        reset_jump_(reset_jump_s) {}

  /// @return false si la mesure arrive trop tard ou vient du futur, et a été rejetée.
  bool push(Time stamp, T value) {
    if (now_ > 0 && stamp > now_ + max_future_) {
      ++future_;
      return false;
    }
    if (released_any_ && stamp < last_released_) {
      ++dropped_;
      return false;
    }
    heap_.push(Item{stamp, next_seq_++, std::move(value)});
    if (heap_.size() > max_pending_) {
      heap_.pop();
      ++overflowed_;
    }
    return true;
  }

  /// @brief Signale l'heure courante de l'appelant.
  /// @return true si l'horloge a reculé : la file vient d'être vidée.
  bool observeClock(Time now) {
    const bool jumped = now_ > 0 && now < now_ - reset_jump_;
    if (jumped) {
      heap_ = {};
      released_any_ = false;
    }
    now_ = now;
    return jumped;
  }

  /// @brief Libère, dans l'ordre, les mesures antérieures à `now - fenêtre`.
  std::vector<std::pair<Time, T>> popReady(Time now) {
    observeClock(now);
    std::vector<std::pair<Time, T>> out;
    while (!heap_.empty() && heap_.top().stamp <= now - window_) {
      Item item = heap_.top();
      heap_.pop();
      last_released_ = item.stamp;
      released_any_ = true;
      out.emplace_back(item.stamp, std::move(item.value));
    }
    return out;
  }

  std::size_t pending() const { return heap_.size(); }
  std::size_t dropped() const { return dropped_; }  ///< arrivés trop tard
  std::size_t rejectedFuture() const { return future_; }
  std::size_t overflowed() const { return overflowed_; }

 private:
  struct Item {
    Time stamp;
    std::uint64_t seq;  ///< départage les ex aequo : ordre d'arrivée conservé
    T value;
  };
  struct Later {
    bool operator()(const Item& a, const Item& b) const {
      return a.stamp > b.stamp || (a.stamp == b.stamp && a.seq > b.seq);
    }
  };

  double window_;
  double max_future_;
  std::size_t max_pending_;
  double reset_jump_;
  Time now_{0};
  std::priority_queue<Item, std::vector<Item>, Later> heap_;
  std::uint64_t next_seq_{0};
  Time last_released_{0};
  bool released_any_{false};
  std::size_t dropped_{0};
  std::size_t future_{0};
  std::size_t overflowed_{0};
};

}  // namespace perception::sync
