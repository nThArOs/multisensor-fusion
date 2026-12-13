/// @file assignment.hpp
/// @brief Association globale pistes / mesures.
#pragma once

#include <vector>

namespace perception::tracking {

/// Coût interdit (paire hors fenêtre de validation).
inline constexpr double kForbiddenCost = 1e9;

/// @brief Affectation de coût total minimal (algorithme hongrois, O(n²m)).
/// @param cost matrice lignes x colonnes (rectangulaire autorisée)
/// @return pour chaque ligne, la colonne affectée ou -1 ; les coûts >= `forbidden`
///         ne sont jamais retenus.
std::vector<int> solveAssignment(const std::vector<std::vector<double>>& cost,
                                 double forbidden = kForbiddenCost);

/// @brief Seuil du χ² à `dof` degrés de liberté (approximation de Wilson-Hilferty).
double chi2Threshold(int dof, double probability);

}  // namespace perception::tracking
