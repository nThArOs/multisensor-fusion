/// @file measurement_model.cpp
/// @brief Modèles cartésien (lidar), sphérique + Doppler (radar) et angulaire (caméra).
#include "perception_core/tracking/measurement_model.hpp"

#include <cmath>

#include "perception_core/common/geometry.hpp"

namespace perception::tracking {
namespace {

/// Jacobienne par différences centrées. `h` doit renvoyer des angles déjà
/// « déroulés » autour de la prédiction pour éviter les sauts de 2π.
template <class H>
Eigen::MatrixXd numericJacobian(const StateVec& x, H&& h, int rows) {
  Eigen::MatrixXd J(rows, 6);
  for (int k = 0; k < 6; ++k) {
    const double eps = 1e-5 * (1.0 + std::abs(x(k)));
    StateVec plus = x, minus = x;
    plus(k) += eps;
    minus(k) -= eps;
    J.col(k) = (h(plus) - h(minus)) / (2.0 * eps);
  }
  return J;
}

/// Position de la cible dans le repère capteur.
Vec3 relativePosition(const StateVec& x, const SensorState& s) {
  return s.world_T_sensor.linear().transpose() * (x.head<3>() - s.world_T_sensor.translation());
}

// ----------------------------------------------------------------------------------- lidar --
class CartesianModel final : public MeasurementModel {
 public:
  explicit CartesianModel(const CartesianMeasurement& m) : m_(m) {}

  Linearization linearize(const StateVec& x) const override {
    Linearization l;
    l.H = Eigen::MatrixXd::Zero(3, 6);
    l.H.leftCols<3>().setIdentity();
    l.innovation = m_.position - x.head<3>();
    l.R = m_.covariance;
    return l;
  }

  std::optional<InitialState> initialState(double velocity_sigma) const override {
    InitialState s;
    s.x << m_.position, Vec3::Zero();
    s.P = StateCov::Zero();
    s.P.topLeftCorner<3, 3>() = m_.covariance;
    s.P.bottomRightCorner<3, 3>() = Mat3::Identity() * velocity_sigma * velocity_sigma;
    return s;
  }

 private:
  CartesianMeasurement m_;
};

// ----------------------------------------------------------------------------------- radar --
class RadarSphericalModel final : public MeasurementModel {
 public:
  explicit RadarSphericalModel(const RadarMeasurement& m) : m_(m) {}

  Linearization linearize(const StateVec& x) const override {
    const Eigen::VectorXd predicted = h(x);
    Linearization l;
    l.H = numericJacobian(
        x,
        [&](const StateVec& s) {
          Eigen::VectorXd z = h(s);
          z(1) = wrapAngle(z(1) - predicted(1));
          return z;
        },
        dimension());
    l.innovation = observed() - predicted;
    l.innovation(1) = wrapAngle(l.innovation(1));
    l.R = sigmas().array().square().matrix().asDiagonal();
    return l;
  }

  std::optional<InitialState> initialState(double velocity_sigma) const override {
    const auto& d = m_.detection;
    const Mat3 r_ws = m_.sensor.world_T_sensor.linear();
    const Vec3 p_sensor = sphericalToCartesian(d.range, d.azimuth, d.elevation);

    // Covariance cartésienne = J · diag(σ²) · Jᵀ, ramenée dans le repère monde.
    const double ca = std::cos(d.azimuth), sa = std::sin(d.azimuth);
    const double ce = std::cos(d.elevation), se = std::sin(d.elevation);
    Mat3 J;
    J << ce * ca, -d.range * ce * sa, -d.range * se * ca,  //
        ce * sa, d.range * ce * ca, -d.range * se * sa,    //
        se, 0, d.range * ce;
    const Vec3 sigma(m_.sigma_range, m_.sigma_azimuth, m_.sigma_elevation);
    const Mat3 cov_sensor = J * sigma.array().square().matrix().asDiagonal() * J.transpose();

    InitialState s;
    s.x.head<3>() = m_.sensor.world_T_sensor * p_sensor;
    // Seule la composante radiale de la vitesse est observée.
    s.x.tail<3>() = m_.sensor.velocity + d.range_rate * (r_ws * p_sensor.normalized());
    s.P = StateCov::Zero();
    s.P.topLeftCorner<3, 3>() = r_ws * cov_sensor * r_ws.transpose() + Mat3::Identity() * 1e-4;
    s.P.bottomRightCorner<3, 3>() = Mat3::Identity() * velocity_sigma * velocity_sigma;
    return s;
  }

 private:
  int dimension() const { return m_.use_range_rate ? 4 : 3; }

  Eigen::VectorXd h(const StateVec& x) const {
    const Vec3 rel = relativePosition(x, m_.sensor);
    const Vec3 rel_vel =
        m_.sensor.world_T_sensor.linear().transpose() * (x.tail<3>() - m_.sensor.velocity);
    Eigen::VectorXd z(dimension());
    z.head<3>() = cartesianToSpherical(rel);
    if (m_.use_range_rate) z(3) = z(0) > 1e-9 ? rel.dot(rel_vel) / z(0) : 0.0;
    return z;
  }

  Eigen::VectorXd observed() const {
    Eigen::VectorXd z(dimension());
    z.head<3>() << m_.detection.range, m_.detection.azimuth, m_.detection.elevation;
    if (m_.use_range_rate) z(3) = m_.detection.range_rate;
    return z;
  }

  Eigen::VectorXd sigmas() const {
    Eigen::VectorXd s(dimension());
    s.head<3>() << m_.sigma_range, m_.sigma_azimuth, m_.sigma_elevation;
    if (m_.use_range_rate) s(3) = m_.sigma_range_rate;
    return s;
  }

  RadarMeasurement m_;
};

// ---------------------------------------------------------------------------------- caméra --
class BearingModel final : public MeasurementModel {
 public:
  explicit BearingModel(const BearingMeasurement& m) : m_(m) {}

  Linearization linearize(const StateVec& x) const override {
    const Eigen::Vector2d predicted = h(x);
    Linearization l;
    l.H = numericJacobian(
        x,
        [&](const StateVec& s) {
          Eigen::Vector2d z = h(s);
          z(0) = wrapAngle(z(0) - predicted(0));
          return Eigen::VectorXd(z);
        },
        2);
    l.innovation = Eigen::Vector2d(wrapAngle(m_.detection.azimuth - predicted(0)),
                                   m_.detection.elevation - predicted(1));
    l.R = Eigen::Vector2d(m_.sigma_azimuth, m_.sigma_elevation)
              .array()
              .square()
              .matrix()
              .asDiagonal();
    return l;
  }

  /// La distance n'est pas observée : une caméra seule ne crée pas de piste.
  std::optional<InitialState> initialState(double) const override { return std::nullopt; }

 private:
  Eigen::Vector2d h(const StateVec& x) const {
    const Vec3 spherical = cartesianToSpherical(relativePosition(x, m_.sensor));
    return {spherical(1), spherical(2)};
  }

  BearingMeasurement m_;
};

/// Regroupe des lambdas en un seul visiteur pour std::visit.
template <class... Ts>
struct Overloaded : Ts... {
  using Ts::operator()...;
};
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;

}  // namespace

std::unique_ptr<MeasurementModel> makeMeasurementModel(const MeasurementData& data) {
  return std::visit(Overloaded{
                        [](const CartesianMeasurement& m) -> std::unique_ptr<MeasurementModel> {
                          return std::make_unique<CartesianModel>(m);
                        },
                        [](const RadarMeasurement& m) -> std::unique_ptr<MeasurementModel> {
                          return std::make_unique<RadarSphericalModel>(m);
                        },
                        [](const BearingMeasurement& m) -> std::unique_ptr<MeasurementModel> {
                          return std::make_unique<BearingModel>(m);
                        },
                    },
                    data);
}

}  // namespace perception::tracking
