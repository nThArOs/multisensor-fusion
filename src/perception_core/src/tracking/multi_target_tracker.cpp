/// @file multi_target_tracker.cpp
#include "perception_core/tracking/multi_target_tracker.hpp"

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>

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

void MultiTargetTracker::processScan(Time stamp, const std::vector<Measurement>& scan) {
  last_stamp_ = std::max(last_stamp_, stamp);
  for (auto& track : tracks_) predictTo(track, stamp);

  // 1. Modèle de mesure et fenêtre de validation pour chaque paire.
  std::vector<std::unique_ptr<MeasurementModel>> models;
  models.reserve(scan.size());
  for (const auto& m : scan) models.push_back(makeMeasurementModel(m.data));

  const std::size_t n_tracks = tracks_.size(), n_meas = scan.size();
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
    if (j < 0) continue;
    used[j] = 1;
    Track& track = tracks_[i];
    kalmanUpdate(track, gates[i][j].lin);
    track.last_update = stamp;
    track.sensor_mask |= sensorBit(scan[j].sensor_id);
    lifecycle_.onUpdate(track);
  }

  // 3. Nouvelles pistes : mesures libres qui ne sont pas un doublon d'une piste confirmée.
  for (std::size_t j = 0; j < n_meas; ++j) {
    if (!used[j] && !near_confirmed[j]) initiate(scan[j], stamp);
  }

  // 4. Élagage.
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return lifecycle_.shouldDelete(t, stamp); }),
                tracks_.end());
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
  lifecycle_.onUpdate(track);
  tracks_.push_back(track);
}

std::vector<Track> MultiTargetTracker::tracksAt(Time t, bool confirmed_only) const {
  std::vector<Track> out;
  for (Track track : tracks_) {
    if (confirmed_only && !track.confirmed()) continue;
    predictTo(track, t);
    out.push_back(track);
  }
  return out;
}

}  // namespace perception::tracking
