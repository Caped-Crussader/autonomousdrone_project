// SensorModel tests (plan Task 7). Unless stated otherwise the sensor is centred above the
// pad looking down: R_MS = I, p_MS = (0, -h, 0) (same convention as landing_core Task 3).
// Spontaneous DEGRADE events are disabled except where a test is about them, so a seed can
// never fire a fault in the middle of an unrelated test.
#include <gtest/gtest.h>

#include <cmath>
#include <numeric>

#include "kipa_sim/sensor_model.hpp"

using kipa_sim::Beacon;
using kipa_sim::Frame;
using kipa_sim::SensorModel;
using kipa_sim::SensorModelConfig;
using kipa_sim::Truth;

namespace {

constexpr double kDt = 1.0 / 380.0;
constexpr double Q = 19660.0 / 65536.0;

SensorModelConfig quietConfig(uint32_t seed = 1) {
  SensorModelConfig c;
  c.seed = seed;
  c.degrade_rate_per_s = 0.0;
  return c;
}

Truth above(double h, double t = 0.0, double x = 0.0, double z = 0.0) {
  Truth tr;
  tr.t = t;
  tr.T_M_S = Eigen::Isometry3d::Identity();
  tr.T_M_S.translation() = Eigen::Vector3d(x, -h, z);
  return tr;
}

int mappedVisible(const SensorModel& m, const Eigen::Isometry3d& T) {
  int n = 0;
  for (const Beacon& b : m.config().beacons)
    if (b.mapped && m.visible(b, T)) ++n;
  return n;
}

const Beacon& beacon(const SensorModel& m, uint32_t id) {
  for (const Beacon& b : m.config().beacons)
    if (b.id == id) return b;
  throw std::runtime_error("no beacon");
}

}  // namespace

// ---------------------------------------------------------------- config

TEST(Config, DefaultBeaconsMatchPlan) {
  const auto bs = kipa_sim::defaultBeacons();
  ASSERT_EQ(bs.size(), 7u);
  int mapped = 0;
  for (const auto& b : bs) mapped += b.mapped;
  EXPECT_EQ(mapped, 6);
  SensorModel m{quietConfig()};
  EXPECT_TRUE(beacon(m, 1665).p_M.isApprox(Eigen::Vector3d(-Q, 0, Q)));
  EXPECT_TRUE(beacon(m, 1677).p_M.isApprox(Eigen::Vector3d(Q, 0, -Q)));
  EXPECT_FALSE(beacon(m, 1668).mapped);
  EXPECT_TRUE(beacon(m, 1668).high_power);
  EXPECT_TRUE(beacon(m, 1668).p_M.isApprox(Eigen::Vector3d(0.0, -0.015, 0.29)));
}

TEST(Config, BeaconsYamlMatchesDefaults) {
  const auto y = kipa_sim::loadBeaconsYaml(std::string(KIPA_SIM_SOURCE_DIR) + "/config/beacons.yaml");
  const auto d = kipa_sim::defaultBeacons();
  ASSERT_EQ(y.size(), d.size());
  for (size_t i = 0; i < d.size(); ++i) {
    EXPECT_EQ(y[i].id, d[i].id);
    EXPECT_LT((y[i].p_M - d[i].p_M).norm(), 1e-6) << y[i].id;
    EXPECT_EQ(y[i].mapped, d[i].mapped);
    EXPECT_EQ(y[i].high_power, d[i].high_power);
  }
}

// ---------------------------------------------------------------- geometry

TEST(Geometry, AllSixAt1m) {
  SensorModel m{quietConfig()};
  EXPECT_EQ(mappedVisible(m, above(1.0).T_M_S), 6);
  EXPECT_TRUE(m.step(above(1.0)).pose.has_value());
}

TEST(Geometry, CornersLostNearGround) {
  SensorModel m{quietConfig()};
  double deg = 0;
  // h = 0.19: corners at 65.9 deg (beyond the 65 deg fade limit), edges at 57.6 deg.
  EXPECT_FALSE(m.visible(beacon(m, 1665), above(0.19).T_M_S, &deg));
  EXPECT_NEAR(deg, 65.9, 0.05);
  EXPECT_TRUE(m.visible(beacon(m, 1678), above(0.19).T_M_S, &deg));
  EXPECT_NEAR(deg, 57.65, 0.05);
  EXPECT_EQ(mappedVisible(m, above(0.19).T_M_S), 2);
  for (int i = 0; i < 20; ++i) EXPECT_FALSE(m.step(above(0.19, i * kDt)).pose.has_value());
  // h = 0.26: corners at 58.5 deg -> pose.
  SensorModel m2{quietConfig()};
  EXPECT_EQ(mappedVisible(m2, above(0.26).T_M_S), 6);
  EXPECT_TRUE(m2.step(above(0.26)).pose.has_value());
}

TEST(Geometry, NothingVeryLow) {
  SensorModel m{quietConfig()};
  double deg = 0;
  EXPECT_FALSE(m.visible(beacon(m, 1678), above(0.13).T_M_S, &deg));
  EXPECT_NEAR(deg, 66.6, 0.1);
  EXPECT_EQ(mappedVisible(m, above(0.13).T_M_S), 0);
}

TEST(Geometry, SmallLedRangeOutdoor) {
  // 8.0 m x 0.72 = 5.76 m.
  SensorModel m{quietConfig()};
  EXPECT_EQ(mappedVisible(m, above(5.9).T_M_S), 0);
  EXPECT_FALSE(m.step(above(5.9)).pose.has_value());
  SensorModel m2{quietConfig()};
  EXPECT_EQ(mappedVisible(m2, above(5.5).T_M_S), 6);
  EXPECT_TRUE(m2.step(above(5.5)).pose.has_value());
}

TEST(Geometry, HomingBeaconRange) {
  // 21.1 m x 0.80 = 16.88 m. Sensor directly above 1668, looking down.
  SensorModel m{quietConfig()};
  const Beacon& b = beacon(m, 1668);
  auto aboveBeacon = [&](double d) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = b.p_M + Eigen::Vector3d(0, -d, 0);
    return T;
  };
  EXPECT_TRUE(m.visible(b, aboveBeacon(16.0)));
  EXPECT_FALSE(m.visible(b, aboveBeacon(17.5)));
  EXPECT_FALSE(m.visible(b, aboveBeacon(0.30)));  // below its 0.40 m minimum range
}

TEST(Geometry, EmissionConeLimitsSmallLeds) {
  // Sensor far out to the side, tilted to look at the pad: the beam leaves the LED at
  // > 80 deg from the pad normal, so the LED is not visible even though it is in the FOV.
  SensorModel m{quietConfig()};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(-3.0, -0.3, 0.0);  // 3 m west, 0.3 m up: 84 deg off normal
  // Rotate the boresight (+y_S) to point from the sensor towards the pad centre.
  const Eigen::Vector3d dir = (-T.translation()).normalized();
  // dir lies in the x-y plane: a rotation about z by atan2(-dir.x, dir.y) maps +y onto it.
  T.linear() = Eigen::AngleAxisd(std::atan2(-dir.x(), dir.y()), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  ASSERT_TRUE((T.linear() * Eigen::Vector3d::UnitY()).isApprox(dir, 1e-12));
  double deg = 0;
  EXPECT_FALSE(m.visible(beacon(m, 1678), T, &deg));
  EXPECT_LT(deg, 60.0);  // it IS inside the field of view
}

TEST(Geometry, CollinearColumnRejected) {
  // h = 0.4, sensor at x = -0.8: the +Q column is at ~70 deg (outside), the -Q column at
  // 51–56 deg (inside). Three collinear beacons -> no pose.
  SensorModel m{quietConfig()};
  const Truth tr = above(0.4, 0.0, -0.8);
  EXPECT_EQ(mappedVisible(m, tr.T_M_S), 3);
  EXPECT_FALSE(m.visible(beacon(m, 1664), tr.T_M_S));
  EXPECT_FALSE(m.step(tr).pose.has_value());
  EXPECT_FALSE(SensorModel::nonCollinear({{-Q, 0, Q}, {-Q, 0, 0}, {-Q, 0, -Q}}));
  EXPECT_TRUE(SensorModel::nonCollinear({{-Q, 0, 0}, {Q, 0, 0}, {Q, 0, Q}}));
}

TEST(Geometry, FadeBandIsProbabilistic) {
  // An edge beacon at ~62.5 deg is seen in roughly half the frames.
  SensorModel m{quietConfig()};
  const double h = Q / std::tan(62.5 * M_PI / 180.0);
  int seen = 0;
  const int N = 2000;
  for (int i = 0; i < N; ++i) {
    const Frame f = m.step(above(h, i * kDt));
    for (const auto& a : f.angles) seen += (a.id == 1678);
  }
  EXPECT_GT(seen, N * 0.35);
  EXPECT_LT(seen, N * 0.65);
}

// ---------------------------------------------------------------- noise

TEST(Noise, Rate) {
  SensorModel m{quietConfig()};
  Frame prev = m.step(above(1.0, 0.0));
  for (int i = 1; i < 3800; ++i) {
    const Frame f = m.step(above(1.0, i * kDt));
    ASSERT_EQ(f.seq, prev.seq + 1);
    ASSERT_NEAR(f.t - prev.t, 1.0 / 380.0, 1e-9);
    prev = f;
  }
}

TEST(Noise, LatencyOneFrame) {
  SensorModel m{quietConfig()};
  EXPECT_NEAR(m.step(above(1.0, 5.0)).t, 5.0 + 1.0 / 380.0, 1e-12);
}

TEST(Noise, JitterSmall) {
  // The jitter statistic of tools/falcon_log_analysis/pose_stats.py ("pos 2nd-diff
  // std/sqrt6"): std of the second difference of position divided by sqrt(6), i.e. the
  // equivalent white-noise sigma. On the real log it is (0.348, 0.537, 0.652) mm (fact-check
  // C3's "0.35-0.65 mm"); plan Task 9 Step 4 accepts 0.3-1.0 mm. (Task 7 compared the raw
  // second-difference std with 0.35-0.65 mm, which made the fake ~2.4x too smooth.)
  SensorModel m{quietConfig(3)};
  std::vector<Eigen::Vector3d> p;
  for (int i = 0; i < 2000; ++i) {
    const Frame f = m.step(above(1.0, i * kDt));
    ASSERT_TRUE(f.pose.has_value());
    p.push_back(f.pose->p);
  }
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> d2;
    for (size_t i = 2; i < p.size(); ++i) d2.push_back(p[i][axis] - 2 * p[i - 1][axis] + p[i - 2][axis]);
    const double mean = std::accumulate(d2.begin(), d2.end(), 0.0) / d2.size();
    double var = 0;
    for (double v : d2) var += (v - mean) * (v - mean);
    const double white = std::sqrt(var / (d2.size() - 1)) / std::sqrt(6.0);
    EXPECT_GE(white, 0.0003) << "axis " << axis;
    EXPECT_LE(white, 0.0010) << "axis " << axis;
  }
}

TEST(Noise, BiasMatchesReportedSigma) {
  // The reported sigma is an accuracy figure (slow bias), fact-check C3. Over 60 s the
  // spread of the position error should match the reported sigma.
  SensorModel m{quietConfig(5)};
  const int N = 380 * 60;
  double sum2 = 0;
  double reported = 0;
  for (int i = 0; i < N; ++i) {
    const Frame f = m.step(above(1.0, i * kDt));
    ASSERT_TRUE(f.pose.has_value());
    sum2 += (f.pose->p - Eigen::Vector3d(0, -1, 0)).squaredNorm() / 3.0;
    reported = std::sqrt(f.pose->var_pos.x());
  }
  const double rms = std::sqrt(sum2 / N);
  EXPECT_GT(rms, 0.6 * reported);
  EXPECT_LT(rms, 1.4 * reported);
}

TEST(Noise, ReportedSigmaMatchesLog) {
  // Reported sigma vs distance d follows the real log's healthy worst-axis medians per
  // distance band (Raw/raw_csv, sima worklog Task 9). Those medians are exact 2^-16 variance
  // levels: k = 4, 7, 19, 56, 73 steps at d = 0.920, 1.076, 1.497, 2.028, 2.281 m
  // (0.78, 1.03, 1.70, 2.92, 3.34 cm). The model is linear in sigma between the points,
  // constant below the first, and continues the last segment's slope beyond the last; the
  // reported variance is quantized down. Expected levels k computed by hand (python) from
  // table sigmas sqrt((k + 0.5) 2^-16).
  const double q16 = 1.0 / 65536.0;
  struct Point {
    double d;
    int k;  // expected reported variance = k * 2^-16
  };
  const Point points[] = {
      {0.920, 4},    // table point: the real median level
      {2.028, 56},   // table point
      {1.2865, 12},  // midway between 1.076 m and 1.497 m: sigma 0.0139736, 12.80 steps
      {0.5, 4},      // below the table: held at the first point
      {5.0, 397},    // beyond (unmeasured): sigma 0.0778444, 397.13 steps
  };
  for (const Point& pt : points) {
    SensorModel m{quietConfig()};
    const Frame f = m.step(above(pt.d));
    ASSERT_TRUE(f.pose.has_value()) << "d=" << pt.d;
    const double var = f.pose->var_pos.x();
    EXPECT_DOUBLE_EQ(var, pt.k * q16) << "d=" << pt.d;
    EXPECT_DOUBLE_EQ(f.pose->var_pos.y(), var);
    EXPECT_DOUBLE_EQ(f.pose->var_pos.z(), var);
    const double att = std::pow(0.4 * M_PI / 180.0, 2);
    EXPECT_DOUBLE_EQ(f.pose->var_att.x(), std::floor(att / q16) * q16);
  }
}

TEST(Config, RejectsBadSigmaTable) {
  auto withTable = [](std::vector<double> d, std::vector<double> s) {
    SensorModelConfig c = quietConfig();
    c.sigma_table_d_m = std::move(d);
    c.sigma_table_m = std::move(s);
    return c;
  };
  EXPECT_THROW(SensorModel{withTable({1.0, 2.0}, {0.01})}, std::invalid_argument);         // lengths differ
  EXPECT_THROW(SensorModel{withTable({1.0}, {0.01})}, std::invalid_argument);              // < 2 points
  EXPECT_THROW(SensorModel{withTable({2.0, 1.0}, {0.01, 0.02})}, std::invalid_argument);   // d not increasing
  EXPECT_THROW(SensorModel{withTable({1.0, 2.0}, {0.01, 0.0})}, std::invalid_argument);    // sigma <= 0
  EXPECT_NO_THROW(SensorModel{withTable({1.0, 2.0}, {0.01, 0.02})});
}

TEST(Noise, RelativeAnglesMatchGeometry) {
  SensorModelConfig c = quietConfig();
  c.angle_noise_rad = 0.0;
  SensorModel m{c};
  const Frame f = m.step(above(1.0));
  bool found = false;
  for (const auto& a : f.angles) {
    if (a.id != 1671) continue;  // (+Q, 0, 0): x_angle = atan(Q / 1)
    found = true;
    EXPECT_NEAR(a.x_angle, std::atan2(Q, 1.0), 1e-12);
    EXPECT_NEAR(a.z_angle, 0.0, 1e-12);
  }
  EXPECT_TRUE(found);
  EXPECT_EQ(f.angles.size(), 7u);  // all 7 visible at 1 m (1668 too)
}

// ---------------------------------------------------------------- failure signature

TEST(FailureSignature, NeverInvalid) {
  // PoseOut has no validity field at all (compile-time), and every pose emitted during an
  // episode is flagged fault_active for the evaluator.
  // (PoseOut is {p, q, var_pos, var_att}: there is deliberately no validity field to check.)
  SensorModel m{quietConfig(9)};
  double t = 0;
  for (int i = 0; i < 100; ++i, t += kDt) ASSERT_FALSE(m.step(above(1.0, t)).fault_active);
  m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3);
  int poses_in_episode = 0;
  for (int i = 0; i < 380 * 2; ++i, t += kDt) {
    const Frame f = m.step(above(1.0, t));
    if (i < 300) {
      EXPECT_TRUE(f.fault_active) << i;  // ramp 0.3 s + freeze 0.25 s + lost
    }
    if (f.pose && f.fault_active) ++poses_in_episode;
  }
  EXPECT_GT(poses_in_episode, 180);  // ramp + freeze frames are emitted, flagged
}

TEST(FailureSignature, DegradeShape) {
  SensorModel m{quietConfig(11)};
  double t = 0;
  for (int i = 0; i < 380; ++i, t += kDt) m.step(above(1.0, t));
  m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3);

  std::vector<Frame> fr;
  for (int i = 0; i < 380 * 5; ++i, t += kDt) fr.push_back(m.step(above(1.0, t)));

  // 1) reported sigma exceeds 0.15 m
  size_t i = 0;
  double max_sigma = 0;
  for (; i < fr.size() && fr[i].pose; ++i) {
    max_sigma = std::max(max_sigma, std::sqrt(fr[i].pose->var_pos.maxCoeff()));
    if (i + 1 < fr.size() && fr[i + 1].pose && fr[i + 1].pose->p == fr[i].pose->p) break;
  }
  EXPECT_GT(max_sigma, 0.15);
  // 2) >= 90 consecutive bit-identical positions
  const Eigen::Vector3d frozen = fr[i].pose->p;
  size_t run = 0;
  for (; i < fr.size() && fr[i].pose && fr[i].pose->p == frozen; ++i) ++run;
  EXPECT_GE(run, 90u);
  // 3) then no pose for 3.0 +- 0.01 s
  const double t_last_frozen = fr[i - 1].t;
  size_t no_pose = 0;
  for (; i < fr.size() && !fr[i].pose; ++i) ++no_pose;
  ASSERT_LT(i, fr.size()) << "never relocked";
  EXPECT_NEAR(no_pose * kDt, 3.0, 0.01);
  EXPECT_NEAR(fr[i].t - t_last_frozen, 3.0, 0.01);
  // 4) the first pose differs from the last frozen one by 0.3 +- 0.05 m
  EXPECT_NEAR((fr[i].pose->p - frozen).norm(), 0.3, 0.05);
  EXPECT_FALSE(fr[i + 1].fault_active);
}

TEST(FailureSignature, DropoutThenRelockJump) {
  SensorModel m{quietConfig(13)};
  double t = 0;
  Eigen::Vector3d last;
  for (int i = 0; i < 380; ++i, t += kDt) last = m.step(above(1.0, t)).pose->p;
  m.injectFault(kipa_sim::kFaultDropout, 1.5, 0.2);
  size_t no_pose = 0;
  Frame f;
  for (;;) {
    f = m.step(above(1.0, t));
    t += kDt;
    if (f.pose) break;
    ++no_pose;
    ASSERT_LT(no_pose, 380u * 10);
  }
  EXPECT_NEAR(no_pose * kDt, 1.5, 0.01);
  EXPECT_NEAR((f.pose->p - last).norm(), 0.2, 0.05);
}

TEST(FailureSignature, NaturalLossNeedsRelocalizeTime) {
  // Fly out of range and back: no pose until 3 s of continuous availability.
  SensorModel m{quietConfig(17)};
  double t = 0;
  for (int i = 0; i < 100; ++i, t += kDt) ASSERT_TRUE(m.step(above(1.0, t)).pose);
  for (int i = 0; i < 100; ++i, t += kDt) ASSERT_FALSE(m.step(above(7.0, t)).pose);  // out of range
  size_t no_pose = 0;
  for (; no_pose < 380 * 5; t += kDt) {
    if (m.step(above(1.0, t)).pose) break;
    ++no_pose;
  }
  EXPECT_NEAR(no_pose * kDt, 3.0, 0.01);
}

TEST(FailureSignature, SpontaneousDegradeRate) {
  // With the default 1/60 s^-1 the model degrades on its own, about once a minute.
  SensorModelConfig c = quietConfig(21);
  c.degrade_rate_per_s = 1.0 / 60.0;
  SensorModel m{c};
  int episodes = 0;
  bool prev = false;
  for (int i = 0; i < 380 * 600; ++i) {
    const bool a = m.step(above(1.0, i * kDt)).fault_active;
    if (a && !prev) ++episodes;
    prev = a;
  }
  EXPECT_GE(episodes, 4);   // expected ~10 in 600 s (minus time spent in episodes)
  EXPECT_LE(episodes, 18);
}

TEST(FailureSignature, InjectReportsAcceptance) {
  // Final review #7: Task 9's InjectFault service must answer `accepted` truthfully, and an
  // accepted fault must really happen (else a scenario could pass without its fault).
  SensorModel m{quietConfig(23)};
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3));  // no frame yet: no 6DOF
  double t = 0;
  for (int i = 0; i < 10; ++i, t += kDt) m.step(above(1.0, t));
  EXPECT_TRUE(m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3));
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3));  // one is already pending
  EXPECT_TRUE(m.step(above(1.0, t)).fault_active);                  // accepted -> it starts
  t += kDt;
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.3));  // already degrading
  EXPECT_TRUE(m.injectFault(kipa_sim::kFaultDropout, 1.0, 0.0));   // a dropout can be forced
  m.step(above(1.0, t));
  t += kDt;
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDropout, 0.0, 0.0));   // zero-length dropout
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDropout, -1.0, 0.0));
  EXPECT_FALSE(m.injectFault(kipa_sim::kFaultDropout, 1.0, -0.1));  // negative jump
  EXPECT_FALSE(m.injectFault(7, 1.0, 0.0));                          // unknown kind
  // Out of range (no 6DOF): nothing to degrade, but a dropout is still meaningful.
  SensorModel far{quietConfig(24)};
  far.step(above(7.0));
  EXPECT_FALSE(far.injectFault(kipa_sim::kFaultDegrade, 0.0, 0.0));
  EXPECT_TRUE(far.injectFault(kipa_sim::kFaultDropout, 0.5, 0.0));
}

TEST(FailureSignature, Seeded) {
  SensorModelConfig c = quietConfig(99);
  c.degrade_rate_per_s = 1.0 / 60.0;
  SensorModel a{c}, b{c};
  for (int i = 0; i < 1000; ++i) {
    const Frame fa = a.step(above(1.0, i * kDt)), fb = b.step(above(1.0, i * kDt));
    ASSERT_EQ(fa.pose.has_value(), fb.pose.has_value());
    if (fa.pose) {
      ASSERT_EQ(fa.pose->p, fb.pose->p);
      ASSERT_EQ(fa.pose->q.coeffs(), fb.pose->q.coeffs());
    }
    ASSERT_EQ(fa.angles.size(), fb.angles.size());
    for (size_t k = 0; k < fa.angles.size(); ++k) ASSERT_EQ(fa.angles[k].x_angle, fb.angles[k].x_angle);
  }
  SensorModelConfig c2 = c;
  c2.seed = 100;
  SensorModel d{c2};
  SensorModel a2{c};
  EXPECT_NE(a2.step(above(1.0)).pose->p, d.step(above(1.0)).pose->p);
}
