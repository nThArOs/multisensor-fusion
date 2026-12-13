/// @file assignment.cpp
#include "perception_core/tracking/assignment.hpp"

#include <cmath>
#include <limits>

namespace perception::tracking {

std::vector<int> solveAssignment(const std::vector<std::vector<double>>& cost, double forbidden) {
  const int n_rows = static_cast<int>(cost.size());
  std::vector<int> result(n_rows, -1);
  if (n_rows == 0 || cost[0].empty()) return result;
  const int n_cols = static_cast<int>(cost[0].size());

  // Méthode des potentiels (Kuhn-Munkres) pour n <= m ; on transpose sinon.
  const bool transposed = n_rows > n_cols;
  const int n = transposed ? n_cols : n_rows;
  const int m = transposed ? n_rows : n_cols;
  const auto c = [&](int i, int j) { return transposed ? cost[j][i] : cost[i][j]; };

  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> u(n + 1, 0), v(m + 1, 0);
  std::vector<int> match(m + 1, 0), way(m + 1, 0);  // match[j] = ligne (1-indexée) de la colonne j

  for (int i = 1; i <= n; ++i) {
    match[0] = i;
    int j0 = 0;
    std::vector<double> min_slack(m + 1, inf);
    std::vector<char> used(m + 1, 0);
    do {
      used[j0] = 1;
      const int i0 = match[j0];
      double delta = inf;
      int j1 = 0;
      for (int j = 1; j <= m; ++j) {
        if (used[j]) continue;
        const double reduced = c(i0 - 1, j - 1) - u[i0] - v[j];
        if (reduced < min_slack[j]) {
          min_slack[j] = reduced;
          way[j] = j0;
        }
        if (min_slack[j] < delta) {
          delta = min_slack[j];
          j1 = j;
        }
      }
      for (int j = 0; j <= m; ++j) {
        if (used[j]) {
          u[match[j]] += delta;
          v[j] -= delta;
        } else {
          min_slack[j] -= delta;
        }
      }
      j0 = j1;
    } while (match[j0] != 0);
    // Remonte le chemin augmentant.
    do {
      const int j1 = way[j0];
      match[j0] = match[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  for (int j = 1; j <= m; ++j) {
    if (match[j] == 0) continue;
    const int row = transposed ? j - 1 : match[j] - 1;
    const int col = transposed ? match[j] - 1 : j - 1;
    if (cost[row][col] < forbidden) result[row] = col;
  }
  return result;
}

double chi2Threshold(int dof, double probability) {
  // Quantile de la loi normale pour les probabilités usuelles.
  const double z = probability >= 0.9999  ? 3.719
                   : probability >= 0.999 ? 3.090
                   : probability >= 0.99  ? 2.326
                   : probability >= 0.95  ? 1.645
                                          : 1.282;
  const double k = dof;
  const double a = 2.0 / (9.0 * k);
  return k * std::pow(1.0 - a + z * std::sqrt(a), 3);
}

}  // namespace perception::tracking
