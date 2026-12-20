// landing_core/estimator.hpp — Kalman filter on the pad position relative to the drone
// (process.md §7).
//
// State x = [r; v_pad] (6): r = pad minus drone (NED), v_pad = pad velocity (NED).
// Predict over dt:  r <- r + (v_pad - v_drone) dt,  v_pad unchanged.
//   F = [[I, dt I], [0, I]]
//   Q = q_a^2 [[dt^3/3 I, dt^2/2 I], [dt^2/2 I, dt I]] + diag(q_v^2 dt I, 0)
//   q_a = accel_noise (pad acceleration noise), q_v = drone_vel_noise (absorbs EKF
//   velocity bias in r).
// Update: H = [I 0], standard Kalman gain, Joseph-form covariance.
//   6DOF:    z = padRelNed(...), R = covPosNed(..., meas_floor_m)
//   bearing: z = padRelFromBearing(...), R = bearingCov(h)
#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>

namespace landing_core {

struct EstimatorConfig {
  bool moving_pad = false;       // informational for the wrapper; q_a is always accel_noise
  double accel_noise = 0.05;     // m/s^2/sqrt(s): 0.05 static, 1.0 moving
  double drone_vel_noise = 0.05; // m/s/sqrt(s), absorbs EKF velocity bias
  double meas_floor_m = 0.01;
  double bearing_sigma_rel = 0.05;
  double bearing_sigma_abs_m = 0.3;
  double init_vel_sigma = 0.5;
  double reset_vel_inflation = 0.3;  // m/s, added (as a sigma) to v_pad on a velocity reset
};

class PadEstimator {
 public:
  using Vec6 = Eigen::Matrix<double, 6, 1>;
  using Mat6 = Eigen::Matrix<double, 6, 6>;

  explicit PadEstimator(EstimatorConfig c);
  // r0 with covariance R0; v_pad = 0 with sigma init_vel_sigma.
  void initialize(double t, const Eigen::Vector3d& r0, const Eigen::Matrix3d& R0);
  bool initialized() const;
  // Propagate to time t (no-op if t <= current filter time).
  void predict(double t, const Eigen::Vector3d& v_drone_N);
  // Squared Mahalanobis distance of measurement z (of r) with covariance R, at the
  // current filter time.
  double mahalanobisSq(const Eigen::Vector3d& z, const Eigen::Matrix3d& R) const;
  // Measurement update at the current filter time (call predict(t, ...) first).
  void update(const Eigen::Vector3d& z, const Eigen::Matrix3d& R);
  // Call when vehicle_local_position vxy/vz_reset_counter changes.
  void inflateVelocity();
  Eigen::Vector3d r() const;
  Eigen::Vector3d vPad() const;
  Mat6 P() const;
  double time() const;            // current filter time (last initialize/predict)
  double lastUpdateTime() const;  // time of the last initialize/update
  const EstimatorConfig& config() const { return c_; }

 private:
  EstimatorConfig c_;
  bool initialized_ = false;
  double t_ = 0.0;
  double t_update_ = 0.0;
  Vec6 x_ = Vec6::Zero();
  Mat6 P_ = Mat6::Identity();
};

// Isotropic bearing-measurement covariance: sigma = bearing_sigma_rel*h + bearing_sigma_abs_m.
Eigen::Matrix3d bearingCov(double h_m, const EstimatorConfig& c);

}  // namespace landing_core
