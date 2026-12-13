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
/// @tparam T charge utile (message, scan…).
template <class T>
class ReorderBuffer {
 public:
  explicit ReorderBuffer(double latency_window_s) : window_(latency_window_s) {}

  /// @return false si la mesure arrive trop tard et a été rejetée.
  bool push(Time stamp, T value) {
    if (released_any_ && stamp < last_released_) {
      ++dropped_;
      return false;
    }
    heap_.push(Item{stamp, next_seq_++, std::move(value)});
    return true;
  }

  /// @brief Libère, dans l'ordre, les mesures antérieures à `now - fenêtre`.
  std::vector<std::pair<Time, T>> popReady(Time now) {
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
  std::size_t dropped() const { return dropped_; }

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
  std::priority_queue<Item, std::vector<Item>, Later> heap_;
  std::uint64_t next_seq_{0};
  Time last_released_{0};
  bool released_any_{false};
  std::size_t dropped_{0};
};

}  // namespace perception::sync
