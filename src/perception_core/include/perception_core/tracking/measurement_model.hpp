/// @file measurement_model.hpp
/// @brief Modèles de mesure : linéarisation h(x) et initialisation de piste.
///
/// Pattern Strategy + fabrique par Visitor : chaque type de mesure a son modèle,
/// le pisteur ne manipule que l'interface `MeasurementModel`.
#pragma once

#include <memory>
#include <optional>

#include "perception_core/tracking/measurement.hpp"
#include "perception_core/tracking/track.hpp"

namespace perception::tracking {

/// Linéarisation d'une mesure autour d'un état : innovation y, jacobienne H, bruit R.
struct Linearization {
  Eigen::VectorXd innovation;
  Eigen::MatrixXd H;
  Eigen::MatrixXd R;

  Eigen::MatrixXd innovationCovariance(const StateCov& P) const {
    return H * P * H.transpose() + R;
  }
  int dimension() const { return static_cast<int>(innovation.size()); }
};

/// État initial proposé par une mesure capable d'initier une piste.
struct InitialState {
  StateVec x;
  StateCov P;
};

class MeasurementModel {
 public:
  virtual ~MeasurementModel() = default;

  virtual Linearization linearize(const StateVec& x) const = 0;

  /// @brief État initial, ou nullopt si la mesure est insuffisante (gisement seul).
  /// @param velocity_sigma incertitude initiale sur la vitesse non observée
  virtual std::optional<InitialState> initialState(double velocity_sigma) const = 0;
};

/// @brief Construit le modèle adapté au type de mesure.
std::unique_ptr<MeasurementModel> makeMeasurementModel(const MeasurementData& data);

}  // namespace perception::tracking
