/// @file multi_target_tracker.cpp
#include "perception_core/tracking/multi_target_tracker.hpp"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <tuple>
#include <variant>

#include "perception_core/common/geometry.hpp"
#include "perception_core/tracking/assignment.hpp"
#include "perception_core/tracking/measurement_model.hpp"

namespace perception::tracking {
namespace {

/// Résultat de la fenêtre de validation d'une paire piste / mesure.
struct Gate {
  bool inside{false};
  double cost{kForbiddenCost};  ///< log-vraisemblance négative : d² + ln|S|
  Linearization lin;
};

Gate evaluateGate(const Track& track, const MeasurementModel& model, double probability) {
  Gate g;
  g.lin = model.linearize(track.x);
  const Eigen::MatrixXd S = g.lin.innovationCovariance(track.P);
  const Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success) return g;
  const double d2 = g.lin.innovation.dot(ldlt.solve(g.lin.innovation));
  if (d2 < chi2Threshold(g.lin.dimension(), probability)) {
    g.inside = true;
    g.cost = d2 + std::log(std::max(S.determinant(), 1e-300));
  }
  return g;
}

/// Mise à jour de Kalman, covariance sous forme de Joseph (reste symétrique définie positive).
void kalmanUpdate(Track& track, const Linearization& lin) {
  const Eigen::MatrixXd S = lin.innovationCovariance(track.P);
  const Eigen::MatrixXd K = track.P * lin.H.transpose() * S.inverse();
  track.x += K * lin.innovation;
  const StateCov I_KH = StateCov::Identity() - K * lin.H;
  track.P = I_KH * track.P * I_KH.transpose() + K * lin.R * K.transpose();
}

std::uint32_t sensorBit(int sensor_id) { return 1u << (sensor_id & 31); }

constexpr double kClockJump = 1.0;  // s, recul d'horodatage au-delà duquel on repart de zéro
constexpr double kHitGivenVehicle = 0.6;  // caméra : véhicule reconnu
constexpr double kHitGivenOther = 0.05;   // caméra : autre objet pris pour un véhicule

/// Mise à jour bayésienne d'une probabilité par un rapport de vraisemblance.
double bayes(double p, double ratio) {
  return std::clamp(p * ratio / (p * ratio + 1.0 - p), 0.02, 0.98);
}

bool isVehicleDetection(const Measurement& m) {
  const auto* b = std::get_if<BearingMeasurement>(&m.data);
  return b && b->vehicle_score >= 0.0;
}

/// Vrai si la mesure prouve à elle seule un déplacement dans le repère monde.
bool showsMotion(const Measurement& m, double min_radial_speed, double min_moving_fraction) {
  if (const auto* lidar = std::get_if<CartesianMeasurement>(&m.data)) {
    return lidar->moving_fraction > min_moving_fraction;
  }
  const auto* radar = std::get_if<RadarMeasurement>(&m.data);
  if (!radar || !radar->use_range_rate) return false;
  const Vec3 line_of_sight =
      radar->sensor.world_T_sensor.linear() *
      sphericalToCartesian(1.0, radar->detection.azimuth, radar->detection.elevation);
  const double radial_speed =
      radar->detection.range_rate + line_of_sight.dot(radar->sensor.velocity);
  return std::abs(radial_speed) > min_radial_speed;
}

}  // namespace

MultiTargetTracker::MultiTargetTracker(const TrackerParams& params,
                                       std::shared_ptr<const MotionModel> motion_model)
    : params_(params),
      motion_(motion_model ? std::move(motion_model)
                           : std::make_shared<ConstantVelocityModel>(params.accel_sigma_xy,
                                                                     params.accel_sigma_z)),
      lifecycle_(params.lifecycle) {}

void MultiTargetTracker::predictTo(Track& track, Time t) const {
  motion_->predict(track.x, track.P, t - track.stamp);
  track.stamp = std::max(track.stamp, t);
}

void MultiTargetTracker::processScan(Time stamp, const std::vector<Measurement>& scan,
                                     const Coverage* coverage) {
  if (stamp < last_stamp_ - kClockJump) reset();
  last_stamp_ = std::max(last_stamp_, stamp);
  for (auto& track : tracks_) predictTo(track, stamp);

  // 1. Modèle de mesure et fenêtre de validation pour chaque paire.
  const std::size_t n_tracks = tracks_.size();
  const std::size_t n_meas = std::min(scan.size(), params_.max_measurements);
  shed_measurements_ += scan.size() - n_meas;
  std::vector<std::unique_ptr<MeasurementModel>> models;
  models.reserve(n_meas);
  for (std::size_t j = 0; j < n_meas; ++j) models.push_back(makeMeasurementModel(scan[j].data));

  std::vector<std::vector<Gate>> gates(n_tracks, std::vector<Gate>(n_meas));
  std::vector<std::vector<double>> cost(n_tracks, std::vector<double>(n_meas, kForbiddenCost));
  std::vector<char> near_confirmed(n_meas, 0);  // mesure plausible pour une piste confirmée
  for (std::size_t i = 0; i < n_tracks; ++i) {
    for (std::size_t j = 0; j < n_meas; ++j) {
      gates[i][j] = evaluateGate(tracks_[i], *models[j], params_.gate_probability);
      cost[i][j] = gates[i][j].cost;
      if (gates[i][j].inside && tracks_[i].confirmed()) near_confirmed[j] = 1;
    }
  }

  // 2. Affectation globale et mise à jour des pistes associées.
  const std::vector<int> assignment = solveAssignment(cost);
  std::vector<char> used(n_meas, 0);
  for (std::size_t i = 0; i < n_tracks; ++i) {
    const int j = assignment[i];
    if (j < 0) {
      // Non détectée alors qu'elle devrait l'être (les occultations ne sont pas modélisées).
      Track& missed = tracks_[i];
      if (coverage && coverage->sees && coverage->sees(missed.position())) {
        const double seen_if_present = coverage->detection_probability *
                                       (coverage->vehicles_only ? missed.vehicle_probability : 1.0);
        missed.existence = bayes(missed.existence, 1.0 - seen_if_present);
        if (coverage->classifies &&
            stamp - missed.last_class_miss >= params_.class_period_s - 1e-3) {
          missed.last_class_miss = stamp;
          missed.vehicle_probability =
              bayes(missed.vehicle_probability, (1.0 - kHitGivenVehicle) / (1.0 - kHitGivenOther));
        }
      }
      continue;
    }
    used[j] = 1;
    Track& track = tracks_[i];
    kalmanUpdate(track, gates[i][j].lin);
    track.last_update = stamp;
    if (coverage) track.existence = bayes(track.existence, coverage->likelihood_ratio);
    if (isVehicleDetection(scan[j]) &&
        stamp - track.last_class_hit >= params_.class_period_s - 1e-3) {
      track.last_class_hit = stamp;
      track.vehicle_probability =
          bayes(track.vehicle_probability, kHitGivenVehicle / kHitGivenOther);
    }
    track.sensor_mask |= sensorBit(scan[j].sensor_id);
    if (showsMotion(scan[j], params_.min_radial_speed, params_.min_moving_fraction)) {
      ++track.moving_hits;
      track.last_motion = stamp;
    }
    lifecycle_.onUpdate(track);
  }

  // 3. Nouvelles pistes : mesures libres qui ne sont pas un doublon d'une piste confirmée.
  for (std::size_t j = 0; j < n_meas; ++j) {
    if (!used[j] && !near_confirmed[j]) initiate(scan[j], stamp);
  }

  // 4. Élagage, puis plafond (règle de délestage de TrackerParams).
  prune(stamp);
  if (tracks_.size() > params_.max_tracks) {
    std::sort(tracks_.begin(), tracks_.end(), [](const Track& a, const Track& b) {
      return std::make_tuple(a.confirmed(), a.existence, a.last_update, b.id) >
             std::make_tuple(b.confirmed(), b.existence, b.last_update, a.id);
    });
    shed_tracks_ += tracks_.size() - params_.max_tracks;
    tracks_.resize(params_.max_tracks);
    std::sort(tracks_.begin(), tracks_.end(),
              [](const Track& a, const Track& b) { return a.id < b.id; });
  }
}

void MultiTargetTracker::prune(Time now) {
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return lifecycle_.shouldDelete(t, now); }),
                tracks_.end());
}

void MultiTargetTracker::reset() {
  tracks_.clear();
  last_stamp_ = 0;
}

void MultiTargetTracker::initiate(const Measurement& m, Time stamp) {
  const auto init = makeMeasurementModel(m.data)->initialState(params_.init_velocity_sigma);
  if (!init) return;
  Track track;
  track.id = next_id_++;
  track.x = init->x;
  track.P = init->P;
  track.stamp = track.created = track.last_update = stamp;
  track.sensor_mask = sensorBit(m.sensor_id);
  if (showsMotion(m, params_.min_radial_speed, params_.min_moving_fraction)) {
    ++track.moving_hits;
    track.last_motion = stamp;
  }
  lifecycle_.onUpdate(track);
  tracks_.push_back(track);
}

std::vector<Track> MultiTargetTracker::tracksAt(Time t, bool confirmed_only) const {
  std::vector<Track> out;
  for (Track track : tracks_) {
    if (confirmed_only && !track.confirmed()) continue;
    if (confirmed_only && track.existence < params_.min_existence) continue;
    if (confirmed_only && track.moving_hits < params_.min_moving_hits) continue;
    if (confirmed_only && params_.min_moving_hits > 0 && params_.motion_timeout_s > 0 &&
        t - track.last_motion > params_.motion_timeout_s &&
        track.velocity().head<2>().norm() < params_.min_radial_speed) {
      continue;
    }
    predictTo(track, t);
    out.push_back(track);
  }
  return out;
}

}  // namespace perception::tracking
