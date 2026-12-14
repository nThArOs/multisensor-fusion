/// @file attention.hpp
/// @brief Décide quel objet la caméra orientable doit aller confirmer.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "perception_core/common/types.hpp"

namespace perception::nav {

/// Objet signalé par le lidar ou le pisteur, repère monde.
struct Candidate {
  Vec3 position{Vec3::Zero()};
  double extent{1.0};  ///< m, plus grande dimension vue par le lidar
  bool moving{false};  ///< vu en mouvement par le radar
};

/// Résultat d'une vérification par la caméra.
struct Verdict {
  Vec3 position{Vec3::Zero()};
  std::string label;
  double belief{0.0};  ///< 0..1, fusion lidar + caméra
  Time stamp{0};
};

/// @brief Priorité d'un objet : ce qui est proche et devant le porteur compte le plus.
double priority(const Candidate& c, const Vec3& ego_position, double ego_heading);

/// @brief Fusionne deux indices indépendants (« ou bruité »).
double fuseBelief(double prior, double evidence);

class AttentionSelector {
 public:
  /// @brief Cible courante : gardée jusqu'au verdict pour que la caméra ait le temps d'arriver.
  std::optional<Candidate> select(const std::vector<Candidate>& candidates,
                                  const Vec3& ego_position, double ego_heading, Time now);

  /// @brief Enregistre ce que la caméra a vu et libère la cible.
  void report(const std::string& label, double camera_confidence, Time now);

  const std::vector<Verdict>& verdicts() const { return verdicts_; }

 private:
  std::optional<Candidate> current_;
  std::vector<Verdict> verdicts_;
};

}  // namespace perception::nav
