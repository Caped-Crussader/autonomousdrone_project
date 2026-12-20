// landing_core estimator — see estimator.hpp for the model (process.md §7).
#include "landing_core/estimator.hpp"

namespace landing_core {

PadEstimator::PadEstimator(EstimatorConfig c) : c_(c) {}

void PadEstimator::initialize(double t, const Eigen::Vector3d& r0, const Eigen::Matrix3d& R0) {
  x_.setZero();
  x_.head<3>() = r0;
  P_.setZero();
  P_.topLeftCorner<3, 3>() = 0.5 * (R0 + R0.transpose());
  P_.bottomRightCorner<3, 3>() = c_.init_vel_sigma * c_.init_vel_sigma * Eigen::Matrix3d::Identity();
  t_ = t;
  t_update_ = t;
  initialized_ = true;
}

bool PadEstimator::initialized() const { return initialized_; }

void PadEstimator::predict(double t, const Eigen::Vector3d& v_drone_N) {
  if (!initialized_) return;
  const double dt = t - t_;
  if (dt <= 0.0) return;

  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  x_.head<3>() += (x_.tail<3>() - v_drone_N) * dt;

  Mat6 F = Mat6::Identity();
  F.topRightCorner<3, 3>() = dt * I;

  const double qa2 = c_.accel_noise * c_.accel_noise;
  const double qv2 = c_.drone_vel_noise * c_.drone_vel_noise;
  Mat6 Q;
  Q.topLeftCorner<3, 3>() = (qa2 * dt * dt * dt / 3.0 + qv2 * dt) * I;
  Q.topRightCorner<3, 3>() = (qa2 * dt * dt / 2.0) * I;
  Q.bottomLeftCorner<3, 3>() = (qa2 * dt * dt / 2.0) * I;
  Q.bottomRightCorner<3, 3>() = (qa2 * dt) * I;

  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
  t_ = t;
}

double PadEstimator::mahalanobisSq(const Eigen::Vector3d& z, const Eigen::Matrix3d& R) const {
  const Eigen::Vector3d y = z - x_.head<3>();
  const Eigen::Matrix3d S = P_.topLeftCorner<3, 3>() + R;
  return y.dot(S.ldlt().solve(y));
}

void PadEstimator::update(const Eigen::Vector3d& z, const Eigen::Matrix3d& R) {
  if (!initialized_) return;
  Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
  H.leftCols<3>().setIdentity();

  const Eigen::Vector3d y = z - x_.head<3>();
  const Eigen::Matrix3d S = H * P_ * H.transpose() + R;
  // K = P H^T S^-1, computed as (S^-1 H P)^T since S and P are symmetric.
  const Eigen::Matrix<double, 6, 3> K = S.ldlt().solve(H * P_).transpose();

  x_ += K * y;
  const Mat6 IKH = Mat6::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();  // Joseph form
  P_ = 0.5 * (P_ + P_.transpose());
  t_update_ = t_;
}

void PadEstimator::inflateVelocity() {
  P_.bottomRightCorner<3, 3>() +=
      c_.reset_vel_inflation * c_.reset_vel_inflation * Eigen::Matrix3d::Identity();
}

Eigen::Vector3d PadEstimator::r() const { return x_.head<3>(); }
Eigen::Vector3d PadEstimator::vPad() const { return x_.tail<3>(); }
PadEstimator::Mat6 PadEstimator::P() const { return P_; }
double PadEstimator::time() const { return t_; }
double PadEstimator::lastUpdateTime() const { return t_update_; }

Eigen::Matrix3d bearingCov(double h_m, const EstimatorConfig& c) {
  const double sigma = c.bearing_sigma_rel * h_m + c.bearing_sigma_abs_m;
  return sigma * sigma * Eigen::Matrix3d::Identity();
}

}  // namespace landing_core
