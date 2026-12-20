// MeasurementGate tests (plan Task 4, process.md §6). Samples at 380 Hz.
//
// The real sensor never sets valid=false; it fails silently: variance inflates, the
// position freezes, output stops, and on relock the pose jumps 10-35 cm. The gate must
// catch every stage of that.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>

#include "landing_core/gate.hpp"

using landing_core::GateConfig;
using landing_core::MeasurementGate;
using landing_core::PoseSample;
using landing_core::Verdict;

namespace {

constexpr double kDt = 1.0 / 380.0;
constexpr double kDeg = M_PI / 180.0;

// A nominal sample: sigma 1 cm, sigma_att 0.4 deg, a small deterministic wobble so that
// consecutive positions are never bit-identical.
PoseSample nominal(int i, double t, double sigma_m = 0.01) {
  PoseSample s;
  s.t = t;
  s.p_MS = Eigen::Vector3d(0.001 * std::sin(0.7 * i), -1.0 + 0.0005 * std::cos(1.3 * i), 0.0002 * i);
  s.var_pos = Eigen::Vector3d::Constant(sigma_m * sigma_m);
  s.var_att = Eigen::Vector3d::Constant(std::pow(0.4 * kDeg, 2));
  return s;
}

}  // namespace

TEST(Gate, AcceptsNominal) {
  MeasurementGate g{GateConfig{}};
  double t = 0.0;
  for (int i = 0; i < 50; ++i, t += kDt) {
    EXPECT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept) << "sample " << i;
  }
  EXPECT_TRUE(g.sixdofTrusted(t));
}

TEST(Gate, AcceptsWhenEstimatorNotInitialised) {
  MeasurementGate g{GateConfig{}};
  EXPECT_EQ(g.evaluate(nominal(0, 0.0), 0.0, std::nullopt, true), Verdict::Accept);
}

TEST(Gate, RejectsStale) {
  MeasurementGate g{GateConfig{}};
  const PoseSample s = nominal(0, 1.0);
  EXPECT_EQ(g.evaluate(s, s.t + 0.031, 1.0, true), Verdict::RejectStale);
  MeasurementGate g2{GateConfig{}};
  EXPECT_EQ(g2.evaluate(s, s.t + 0.029, 1.0, true), Verdict::Accept);
}

TEST(Gate, RejectsHighVariance) {
  {
    MeasurementGate g{GateConfig{}};
    PoseSample s = nominal(0, 0.0);
    s.var_pos.x() = 0.06 * 0.06;
    EXPECT_EQ(g.evaluate(s, s.t, 1.0, true), Verdict::RejectVariance);
  }
  {
    MeasurementGate g{GateConfig{}};
    PoseSample s = nominal(0, 0.0);
    s.var_att.y() = std::pow(2.1 * kDeg, 2);
    EXPECT_EQ(g.evaluate(s, s.t, 1.0, true), Verdict::RejectVariance);
  }
}

TEST(Gate, DistanceScaledVarianceThreshold) {
  // Healthy sigma grows with distance (real log: worst axis 0.8 cm at 0.8 m, 3.3 cm at 2.4 m),
  // so the position-variance limit may scale with it:
  //   limit = max(sigma_pos_max_m, sigma_pos_rel_per_m * |p_MS|)
  // (sima worklog, "sigma gate vs homing floor").
  auto at = [](int i, double d, double sigma) {
    PoseSample s = nominal(i, i * kDt, sigma);
    s.p_MS = Eigen::Vector3d(0.001 * std::sin(0.7 * i), -d, 0.0005 * std::cos(1.3 * i));
    return s;
  };
  {
    // Default 0: the fixed 5 cm limit of process.md §6, unchanged. The fake's healthy
    // 6.25 cm at the 5 m homing floor is rejected.
    MeasurementGate g{GateConfig{}};
    EXPECT_EQ(g.config().sigma_pos_rel_per_m, 0.0);
    const PoseSample s = at(0, 5.0, 0.0625);
    EXPECT_EQ(g.evaluate(s, s.t, std::nullopt, true), Verdict::RejectVariance);
  }
  GateConfig cfg;
  cfg.sigma_pos_rel_per_m = 0.03;
  {
    MeasurementGate g{cfg};  // at 5 m the limit is 15 cm
    const PoseSample a = at(0, 5.0, 0.0625);
    EXPECT_EQ(g.evaluate(a, a.t, std::nullopt, true), Verdict::Accept);
    const PoseSample b = at(1, 5.0, 0.16);
    EXPECT_EQ(g.evaluate(b, b.t, std::nullopt, true), Verdict::RejectVariance);
  }
  {
    // Near the ground the 5 cm floor of the limit still applies (0.03 * 1 m = 3 cm < 5 cm).
    MeasurementGate g{cfg};
    const PoseSample a = at(0, 1.0, 0.04);
    EXPECT_EQ(g.evaluate(a, a.t, std::nullopt, true), Verdict::Accept);
    const PoseSample b = at(1, 1.0, 0.06);
    EXPECT_EQ(g.evaluate(b, b.t, std::nullopt, true), Verdict::RejectVariance);
  }
  {
    // The real failures (peak 15–89 cm at 1.9–2.8 m) are still rejected: at 2.8 m the limit is 8.4 cm.
    MeasurementGate g{cfg};
    const PoseSample s = at(0, 2.8, 0.15);
    EXPECT_EQ(g.evaluate(s, s.t, std::nullopt, true), Verdict::RejectVariance);
  }
}

TEST(Gate, RejectsNonFiniteSample) {
  // A NaN/Inf position or attitude must never be accepted, in particular not as the first
  // sample (estimator uninitialised -> no innovation check), which would initialise the
  // Kalman filter with NaN.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  {
    MeasurementGate g{GateConfig{}};
    PoseSample s = nominal(0, 0.0);
    s.p_MS.x() = nan;
    EXPECT_EQ(g.evaluate(s, s.t, std::nullopt, true), Verdict::RejectVariance);
    EXPECT_FALSE(g.sixdofTrusted(s.t));
  }
  {
    MeasurementGate g{GateConfig{}};
    PoseSample s = nominal(0, 0.0);
    s.p_MS.z() = inf;
    EXPECT_EQ(g.evaluate(s, s.t, std::nullopt, true), Verdict::RejectVariance);
  }
  {
    MeasurementGate g{GateConfig{}};
    PoseSample s = nominal(0, 0.0);
    s.q_MS = Eigen::Quaterniond(nan, 0, 0, 0);
    EXPECT_EQ(g.evaluate(s, s.t, std::nullopt, true), Verdict::RejectVariance);
  }
  {
    // After a bad sample, a good one is accepted normally.
    MeasurementGate g{GateConfig{}};
    PoseSample bad = nominal(0, 0.0);
    bad.p_MS.y() = nan;
    g.evaluate(bad, bad.t, std::nullopt, true);
    const PoseSample good = nominal(1, kDt);
    EXPECT_EQ(g.evaluate(good, good.t, std::nullopt, true), Verdict::Accept);
  }
}

TEST(Gate, RejectsFreeze) {
  MeasurementGate g{GateConfig{}};
  PoseSample s = nominal(0, 0.0);
  EXPECT_EQ(g.evaluate(s, s.t, 1.0, true), Verdict::Accept);
  s.t += kDt;
  EXPECT_EQ(g.evaluate(s, s.t, 1.0, true), Verdict::Accept);
  s.t += kDt;
  EXPECT_EQ(g.evaluate(s, s.t, 1.0, true), Verdict::RejectFrozen);
  // A fresh position ends the freeze.
  PoseSample s2 = nominal(5, s.t + kDt);
  EXPECT_EQ(g.evaluate(s2, s2.t, 1.0, true), Verdict::Accept);
}

TEST(Gate, SettleAfterGap) {
  MeasurementGate g{GateConfig{}};
  double t = 0.0;
  int i = 0;
  for (; i < 10; ++i, t += kDt) ASSERT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept);
  t += 0.25;  // gap > gap_s (0.2 s)
  for (int k = 0; k < 25; ++k, ++i, t += kDt) {
    const Verdict v = g.evaluate(nominal(i, t), t, 1.0, true);
    if (k < 20) {
      EXPECT_EQ(v, Verdict::RejectSettling) << "post-gap sample " << k + 1;
    } else {
      EXPECT_EQ(v, Verdict::Accept) << "post-gap sample " << k + 1;
    }
  }
}

TEST(Gate, SettlingCountsOnlySamplesPassingEarlierChecks) {
  // A high-variance sample during settling does not use up a settling slot.
  MeasurementGate g{GateConfig{}};
  double t = 0.0;
  int i = 0;
  ASSERT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept);
  t += 0.3;
  ++i;
  PoseSample bad = nominal(i, t);
  bad.var_pos.z() = 0.1 * 0.1;
  EXPECT_EQ(g.evaluate(bad, t, 1.0, true), Verdict::RejectVariance);
  for (int k = 0; k < 20; ++k) {
    t += kDt;
    ++i;
    EXPECT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::RejectSettling) << k;
  }
  t += kDt;
  ++i;
  EXPECT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept);
}

TEST(Gate, LostAfterSilence) {
  MeasurementGate g{GateConfig{}};
  EXPECT_FALSE(g.sixdofTrusted(0.0));  // nothing accepted yet
  ASSERT_EQ(g.evaluate(nominal(0, 0.0), 0.0, 1.0, true), Verdict::Accept);
  EXPECT_TRUE(g.sixdofTrusted(0.29));
  EXPECT_FALSE(g.sixdofTrusted(0.31));
}

TEST(Gate, DriftReinit) {
  for (bool allowed : {true, false}) {
    MeasurementGate g{GateConfig{}};
    double t = 0.0;
    for (int i = 0; i < 20; ++i, t += kDt) {
      ASSERT_EQ(g.evaluate(nominal(i, t), t, 50.0, allowed), Verdict::RejectInnovation) << i;
    }
    EXPECT_FALSE(g.sixdofTrusted(t));
    const Verdict v21 = g.evaluate(nominal(20, t), t, 50.0, allowed);
    if (allowed) {
      EXPECT_EQ(v21, Verdict::ReinitEstimator);
      EXPECT_TRUE(g.sixdofTrusted(t));
      // Counter reset: the next large innovation is an ordinary rejection again.
      t += kDt;
      EXPECT_EQ(g.evaluate(nominal(21, t), t, 50.0, allowed), Verdict::RejectInnovation);
    } else {
      EXPECT_EQ(v21, Verdict::RejectInnovation);
    }
  }
}

TEST(Gate, InnovationRunBrokenByAccept) {
  MeasurementGate g{GateConfig{}};
  double t = 0.0;
  int i = 0;
  for (; i < 15; ++i, t += kDt) ASSERT_EQ(g.evaluate(nominal(i, t), t, 50.0, true), Verdict::RejectInnovation);
  ASSERT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept);
  ++i;
  t += kDt;
  for (int k = 0; k < 20; ++k, ++i, t += kDt) {
    EXPECT_EQ(g.evaluate(nominal(i, t), t, 50.0, true), Verdict::RejectInnovation) << k;
  }
  EXPECT_EQ(g.evaluate(nominal(i, t), t, 50.0, true), Verdict::ReinitEstimator);
}

TEST(Gate, ResetClearsState) {
  MeasurementGate g{GateConfig{}};
  ASSERT_EQ(g.evaluate(nominal(0, 0.0), 0.0, 1.0, true), Verdict::Accept);
  g.reset();
  EXPECT_FALSE(g.sixdofTrusted(0.0));
  // After reset, a sample 1 s later is not treated as post-gap.
  EXPECT_EQ(g.evaluate(nominal(1, 1.0), 1.0, 1.0, true), Verdict::Accept);
}

TEST(Gate, RealFailureSignature) {
  // The measured failure from Raw/falcon_log.bin, replayed as a synthetic sequence.
  const GateConfig cfg;
  MeasurementGate g{cfg};
  double t = 0.0;
  int i = 0;
  for (; i < 100; ++i, t += kDt) ASSERT_EQ(g.evaluate(nominal(i, t), t, 1.0, true), Verdict::Accept);

  // 1) sigma ramps 1 cm -> 89 cm over 200 samples.
  for (int k = 0; k < 200; ++k, ++i, t += kDt) {
    const double sigma = 0.01 + (0.89 - 0.01) * k / 199.0;
    const Verdict v = g.evaluate(nominal(i, t, sigma), t, 1.0, true);
    if (sigma > cfg.sigma_pos_max_m) {
      EXPECT_NE(v, Verdict::Accept) << "ramp sample " << k << " sigma " << sigma;
    }
  }
  // 2) 97 frozen samples (bit-identical position, sigma still 89 cm).
  PoseSample frozen = nominal(i, t, 0.89);
  for (int k = 0; k < 97; ++k, t += kDt) {
    frozen.t = t;
    EXPECT_NE(g.evaluate(frozen, t, 1.0, true), Verdict::Accept) << "frozen sample " << k;
  }
  ++i;
  // 3) 3.0 s of silence: trust must drop.
  const double silence_start = t;
  for (double tq = silence_start + 0.31; tq < silence_start + 3.0; tq += 0.1) {
    EXPECT_FALSE(g.sixdofTrusted(tq)) << "t=" << tq;
  }
  t = silence_start + 3.0;
  // 4) relock: samples jumped by 0.355 m, sigma nominal again.
  for (int k = 0; k < 20; ++k, ++i, t += kDt) {
    PoseSample s = nominal(i, t);
    s.p_MS.x() += 0.355;
    EXPECT_EQ(g.evaluate(s, t, 1.0, true), Verdict::RejectSettling) << "post-relock sample " << k;
  }
}
