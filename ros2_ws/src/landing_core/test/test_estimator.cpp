// PadEstimator tests (plan Task 5, process.md §7).
// State x = [r; v_pad]: r = pad minus drone (NED), v_pad = pad velocity (NED).
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "landing_core/estimator.hpp"

using landing_core::EstimatorConfig;
using landing_core::PadEstimator;

namespace {

constexpr double kRate = 380.0;
constexpr double kDt = 1.0 / kRate;

struct NoisyMeas {
  explicit NoisyMeas(unsigned seed, double sigma) : rng(seed), n(0.0, sigma), sigma(sigma) {}
  Eigen::Vector3d operator()(const Eigen::Vector3d& truth) { return truth + Eigen::Vector3d(n(rng), n(rng), n(rng)); }
  Eigen::Matrix3d R() const { return sigma * sigma * Eigen::Matrix3d::Identity(); }
  std::mt19937 rng;
  std::normal_distribution<double> n;
  double sigma;
};

}  // namespace

TEST(Estimator, NotInitialisedUntilInitialize) {
  PadEstimator est{EstimatorConfig{}};
  EXPECT_FALSE(est.initialized());
  est.initialize(0.0, Eigen::Vector3d(1, 2, 3), 0.01 * Eigen::Matrix3d::Identity());
  EXPECT_TRUE(est.initialized());
  EXPECT_TRUE(est.r().isApprox(Eigen::Vector3d(1, 2, 3)));
  EXPECT_TRUE(est.vPad().isZero());
  EXPECT_DOUBLE_EQ(est.lastUpdateTime(), 0.0);
}

TEST(Estimator, StaticConverges) {
  const Eigen::Vector3d truth(2, -1, 5);
  NoisyMeas meas(42, 0.02);
  PadEstimator est{EstimatorConfig{}};
  double t = 0.0;
  est.initialize(t, meas(truth), meas.R());
  for (int i = 1; i < static_cast<int>(5.0 * kRate); ++i) {
    t = i * kDt;
    est.predict(t, Eigen::Vector3d::Zero());
    est.update(meas(truth), meas.R());
  }
  EXPECT_LT((est.r() - truth).norm(), 0.01) << "r=" << est.r().transpose();
  EXPECT_LT(est.vPad().norm(), 0.05) << "vPad=" << est.vPad().transpose();
  EXPECT_DOUBLE_EQ(est.lastUpdateTime(), t);
}

TEST(Estimator, DroneMotionPredicted) {
  // Drone moves north at 1 m/s; no measurements for 0.5 s -> r.x shrinks by 0.5 m.
  PadEstimator est{EstimatorConfig{}};
  est.initialize(0.0, Eigen::Vector3d(3, 0, 5), 1e-4 * Eigen::Matrix3d::Identity());
  const Eigen::Vector3d v_drone(1, 0, 0);
  for (int i = 1; i <= 50; ++i) est.predict(i * 0.01, v_drone);
  EXPECT_NEAR(est.r().x(), 3.0 - 0.5, 0.01);
  EXPECT_NEAR(est.r().y(), 0.0, 1e-12);
  EXPECT_NEAR(est.r().z(), 5.0, 1e-12);
  // Covariance grows while predicting without measurements.
  EXPECT_GT(est.P()(0, 0), 1e-4);
}

// Pad moving east at 2 m/s, drone hovering, 3 s of 380 Hz measurements.
// Returns {|vPad - truth|, |r predicted 0.5 s ahead - truth|}.
static std::pair<double, double> runMovingPad(unsigned seed, double meas_sigma) {
  EstimatorConfig cfg;
  cfg.moving_pad = true;
  cfg.accel_noise = 1.0;  // the moving-pad value (plan: 0.05 static, 1.0 moving)
  PadEstimator est{cfg};
  NoisyMeas meas(seed, meas_sigma);
  const Eigen::Vector3d r0(1, -2, 4);
  const Eigen::Vector3d v_pad(0, 2, 0);
  auto truth = [&](double t) { return Eigen::Vector3d(r0 + v_pad * t); };

  double t = 0.0;
  est.initialize(t, meas(truth(t)), meas.R());
  for (int i = 1; i <= static_cast<int>(3.0 * kRate); ++i) {
    t = i * kDt;
    est.predict(t, Eigen::Vector3d::Zero());
    est.update(meas(truth(t)), meas.R());
  }
  PadEstimator ahead = est;
  ahead.predict(t + 0.5, Eigen::Vector3d::Zero());
  return {(est.vPad() - v_pad).norm(), (ahead.r() - truth(t + 0.5)).norm()};
}

TEST(Estimator, MovingPadTracksVelocity) {
  // Ruling (see docs/sim/sima-approach-a-worklog.md, Task 5): with accel_noise 1.0 a single
  // noisy run is a seed lottery (2 cm white noise: |v err| < 0.1 in only 30 % of seeds,
  // although the filter is consistent). The plan's tolerances are therefore checked as an
  // RMS over 100 fixed seeds, with 5 mm white noise: still 10x the measured 0.5 mm jitter;
  // the sensor's cm-level error is a slow bias, not white noise.
  double sv = 0.0, sa = 0.0;
  const int N = 100;
  for (unsigned seed = 1; seed <= N; ++seed) {
    const auto [ev, ea] = runMovingPad(seed, 0.005);
    sv += ev * ev;
    sa += ea * ea;
  }
  EXPECT_LT(std::sqrt(sv / N), 0.1) << "RMS |vPad - (0,2,0)|";
  EXPECT_LT(std::sqrt(sa / N), 0.08) << "RMS |r(+0.5 s) - truth|";
}

TEST(Estimator, ConsistentWithCovariance) {
  // The filter must not be over-confident: over many seeds the actual squared error of r is,
  // on average, no larger than trace(P_rr) (normalised estimation error <= 1, with margin).
  double nees_sum = 0.0;
  const int N = 60;
  for (unsigned seed = 1; seed <= N; ++seed) {
    NoisyMeas meas(1000 + seed, 0.02);
    const Eigen::Vector3d truth(2, -1, 5);
    PadEstimator est{EstimatorConfig{}};
    est.initialize(0.0, meas(truth), meas.R());
    for (int i = 1; i < 760; ++i) {
      est.predict(i * kDt, Eigen::Vector3d::Zero());
      est.update(meas(truth), meas.R());
    }
    const Eigen::Vector3d e = est.r() - truth;
    nees_sum += e.dot(est.P().topLeftCorner<3, 3>().ldlt().solve(e)) / 3.0;
  }
  EXPECT_LT(nees_sum / N, 1.3);
}

TEST(Estimator, MahalanobisRejectsJump) {
  const Eigen::Vector3d truth(0.5, 0.2, 3);
  NoisyMeas meas(3, 0.01);
  PadEstimator est{EstimatorConfig{}};
  double t = 0.0;
  est.initialize(t, meas(truth), meas.R());
  for (int i = 1; i < 380; ++i) {
    t = i * kDt;
    est.predict(t, Eigen::Vector3d::Zero());
    est.update(meas(truth), meas.R());
  }
  const Eigen::Matrix3d R = 0.01 * 0.01 * Eigen::Matrix3d::Identity();
  EXPECT_LT(est.mahalanobisSq(truth, R), 11.345);
  EXPECT_GT(est.mahalanobisSq(truth + Eigen::Vector3d(0.30, 0, 0), R), 11.345);
}

TEST(Estimator, BearingUpdateCoarse) {
  EstimatorConfig cfg;
  const Eigen::Matrix3d R0 = landing_core::bearingCov(10.0, cfg);
  EXPECT_NEAR(std::sqrt(R0(0, 0)), 0.05 * 10 + 0.3, 1e-12);
  EXPECT_NEAR(R0(0, 1), 0.0, 1e-15);
  PadEstimator est{cfg};
  est.initialize(0.0, Eigen::Vector3d(4, 3, 10), R0);
  for (int k = 0; k < 3; ++k) EXPECT_NEAR(std::sqrt(est.P()(k, k)), 0.8, 1e-6);
  for (int k = 3; k < 6; ++k) EXPECT_NEAR(std::sqrt(est.P()(k, k)), cfg.init_vel_sigma, 1e-6);
}

TEST(Estimator, InflateVelocityAddsVariance) {
  EstimatorConfig cfg;
  PadEstimator est{cfg};
  est.initialize(0.0, Eigen::Vector3d(0, 0, 3), 1e-4 * Eigen::Matrix3d::Identity());
  const double before = est.P()(3, 3);
  est.inflateVelocity();
  EXPECT_NEAR(est.P()(3, 3), before + cfg.reset_vel_inflation * cfg.reset_vel_inflation, 1e-12);
  EXPECT_NEAR(est.P()(0, 0), 1e-4, 1e-15);
}

TEST(Estimator, CovarianceStaysSymmetricPositive) {
  NoisyMeas meas(11, 0.02);
  PadEstimator est{EstimatorConfig{}};
  est.initialize(0.0, meas(Eigen::Vector3d(1, 1, 2)), meas.R());
  for (int i = 1; i < 2000; ++i) {
    est.predict(i * kDt, Eigen::Vector3d(0.1, -0.2, 0.0));
    est.update(meas(Eigen::Vector3d(1, 1, 2) - Eigen::Vector3d(0.1, -0.2, 0.0) * i * kDt), meas.R());
  }
  const Eigen::Matrix<double, 6, 6> P = est.P();
  EXPECT_LT((P - P.transpose()).cwiseAbs().maxCoeff(), 1e-15);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(P);
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
}
