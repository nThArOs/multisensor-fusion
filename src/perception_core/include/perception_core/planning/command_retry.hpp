/// @file command_retry.hpp
/// @brief Envoi d'une commande avec acquittement et nombre d'essais borné.
#pragma once

#include <optional>

#include "perception_core/common/types.hpp"

namespace perception::planning {

/// @brief Une commande unique : renvoyée tant qu'elle n'est pas acceptée, au plus
///        `max_attempts` fois, espacées de `ack_timeout_s`. Un refus ne raccourcit pas
///        l'attente : l'autopilote a ainsi le temps de devenir prêt.
class CommandRetry {
 public:
  explicit CommandRetry(double ack_timeout_s = 1.0, int max_attempts = 10)
      : ack_timeout_s_(ack_timeout_s), max_attempts_(max_attempts) {}

  /// @return vrai s'il faut (r)envoyer la commande maintenant (l'essai est alors compté).
  bool shouldSend(Time now) {
    if (accepted_ || attempts_ >= max_attempts_) return false;
    if (last_sent_ && now - *last_sent_ < ack_timeout_s_) return false;
    last_sent_ = now;
    ++attempts_;
    return true;
  }

  /// Acquittement positif ; ignoré si la commande n'a pas été envoyée.
  void accept() { accepted_ = attempts_ > 0; }

  bool accepted() const { return accepted_; }
  /// Vrai si tous les essais sont épuisés, le dernier délai d'attente compris.
  bool failed(Time now) const {
    return !accepted_ && attempts_ >= max_attempts_ &&
           (!last_sent_ || now - *last_sent_ >= ack_timeout_s_);
  }

 private:
  double ack_timeout_s_;
  int max_attempts_;
  int attempts_{0};
  bool accepted_{false};
  std::optional<Time> last_sent_;
};

}  // namespace perception::planning
