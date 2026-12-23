// Tests for landing_offboard's ROS-free core (plan Task 10): the glue between the PX4 data,
// the Kipa samples and landing_core's gate, estimator and FSM. The landing_core pieces have
// their own tests; these pin what the wrapper adds: latency, buffers, the reinit height,
// the bearing path, dead reckoning, setpoint latching, engagement and clock resets, and
// command repetition. Geometry is derived by hand in the comments.
//
// Calls are made in time order, as in the node (each callback passes now()): a call more
// than 0.1 s in the past means the clock was reset.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "landing_controller.hpp"

using landing_core::BearingSample;
using landing_core::Command;
using landing_core::PoseSample;
using landing_core::State;
using landing_core::Verdict;
using landing_offboard::ControllerConfig;
using landing_offboard::LandingController;
using landing_offboard::LocalPosition;
using landing_offboard::TickOutput;
using Eigen::Vector3d;

namespace {

Eigen::Quaterniond yawQ(double yaw) { return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ())); }

ControllerConfig cfg() {
  ControllerConfig c;
  c.gate.sigma_pos_rel_per_m = 0.03;  // the sim landing.yaml value
  c.pad_altitude_from_home = false;   // pad top at local z = 0 unless a test says otherwise
  return c;
}

LocalPosition lpAt(const Vector3d& p, const Vector3d& v = Vector3d::Zero(), double heading = 0.0) {
  LocalPosition lp;
  lp.p_N = p;
  lp.v_N = v;
  lp.xy_valid = lp.z_valid = lp.v_xy_valid = lp.v_z_valid = true;
  lp.heading = heading;
  return lp;
}

// One PX4 attitude (level, yaw) and local position at time t.
void px4At(LandingController& c, double t, const Vector3d& p, const Vector3d& v = Vector3d::Zero(), double yaw = 0.0) {
  c.onAttitude(t, yawQ(yaw));
  c.onLocalPosition(t, lpAt(p, v, yaw));
}

// The same at 250 Hz over [t0, t1].
void feedPx4(LandingController& c, double t0, double t1, const Vector3d& p, const Vector3d& v = Vector3d::Zero(),
             double yaw = 0.0) {
  for (int k = 0; t0 + 0.004 * k <= t1 + 1e-9; ++k) px4At(c, t0 + 0.004 * k, p, v, yaw);
}

// A 6DOF sample for which landing_core::padRelNed gives r_N (pad centre minus body, NED),
// for a level drone at `yaw` over a pad whose front (+z_M) points north. With R_NM =
// vendorR_BS() (Task 3's convention: level at yaw 0, R_MN R_NB R_BS = I):
//   p_B = R_NB^T r_N, p_S = R_BS^T (p_B - t_BS), R_MS = R_NM^T R_NB R_BS, p_MS = -R_MS p_S.
PoseSample sample6(double t, const Vector3d& r_N, double sigma = 0.01, double yaw = 0.0) {
  const Eigen::Matrix3d R_BS = landing_core::vendorR_BS();
  const Vector3d t_BS(0, 0, 0.127);
  const Eigen::Matrix3d R_NB = yawQ(yaw).toRotationMatrix();
  const Eigen::Matrix3d R_NM = landing_core::vendorR_BS();
  const Vector3d p_S = R_BS.transpose() * (R_NB.transpose() * r_N - t_BS);
  const Eigen::Matrix3d R_MS = R_NM.transpose() * R_NB * R_BS;
  PoseSample s;
  s.t = t;
  s.p_MS = -R_MS * p_S;
  s.q_MS = Eigen::Quaterniond(R_MS);
  s.var_pos = Vector3d::Constant(sigma * sigma);
  s.var_att = Vector3d::Constant(1e-5);
  return s;
}

// The 1668 bearing for the same geometry: 1668 sits at R_NM (0, -0.015, 0.29) =
// (0.29, 0, -0.015) from the pad centre, i.e. 0.29 m north and 1.5 cm above the pad top.
BearingSample bearing1668(double t, const Vector3d& r_N, double yaw = 0.0) {
  const Eigen::Matrix3d R_NB = yawQ(yaw).toRotationMatrix();
  const Vector3d b_N = r_N + landing_core::vendorR_BS() * Vector3d(0, -0.015, 0.29);  // 1668 minus body
  const Vector3d d_S = landing_core::vendorR_BS().transpose() * (R_NB.transpose() * b_N - Vector3d(0, 0, 0.127));
  BearingSample b;
  b.t = t;
  b.id = 1668;
  b.x_angle = std::atan2(d_S.x(), d_S.y());  // ray in S proportional to (tan x, 1, tan z)
  b.z_angle = std::atan2(d_S.z(), d_S.y());
  return b;
}

int verdicts(const LandingController& c, Verdict v) { return c.stats().verdicts[static_cast<int>(v)]; }

// Kipa frames at 380 Hz over [ta, tb) (6DOF and/or 1668 bearings of a static pad at r_N),
// delivered 1 ms after their stamp, with PX4 data (static drone at p, yaw) interleaved and
// 50 Hz ticks. The 6DOF samples carry ~0.2 mm of deterministic jitter, like the real sensor:
// bit-identical samples would (rightly) be rejected by the gate's freeze check.
std::vector<TickOutput> run(LandingController& c, double ta, double tb, const Vector3d& r_N, bool sixdof,
                            bool bearings, const Vector3d& p = Vector3d(0, 0, -3), double yaw = 0.0) {
  std::vector<TickOutput> outs;
  double next_tick = ta;
  for (int i = 0; ta + i / 380.0 < tb; ++i) {
    const double t = ta + i / 380.0;
    c.onAttitude(t, yawQ(yaw));
    c.onLocalPosition(t, lpAt(p, Vector3d::Zero(), yaw));
    const Vector3d jitter(2e-4 * std::sin(1.3 * i), 2e-4 * std::cos(0.7 * i), 1e-4 * std::sin(0.9 * i));
    if (sixdof) c.onPose(t + 0.001, sample6(t, r_N + jitter, 0.01, yaw));
    if (bearings) c.onBearing(t + 0.001, bearing1668(t, r_N, yaw));
    if (t + 0.001 >= next_tick) {
      outs.push_back(c.tick(t + 0.001));
      next_tick += 0.02;
    }
  }
  return outs;
}

}  // namespace

// ---------------------------------------------------------------- 6DOF path

TEST(Controller, PoseInitialisesAtTheLatencyCorrectedStamp) {
  // Pad 0.5 m N, 0.2 m W of the body and 3.0 m below it. The sample is stamped 1.000 and
  // the sensor latency is 3 ms, so the filter starts at 0.997.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3));
  const Vector3d r(0.5, -0.2, 3.0);
  c.onPose(1.001, sample6(1.0, r));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_NEAR(c.estimator().time(), 0.997, 1e-12);
  EXPECT_NEAR(c.estimator().lastUpdateTime(), 0.997, 1e-12);
  EXPECT_TRUE(c.estimator().r().isApprox(r, 1e-9)) << c.estimator().r().transpose();
  EXPECT_EQ(verdicts(c, Verdict::Accept), 1);
}

TEST(Controller, PoseWithoutPixhawkDataIsSkipped) {
  const Vector3d r(0.5, -0.2, 3.0);
  LandingController none(cfg());
  none.onPose(1.001, sample6(1.0, r));
  EXPECT_FALSE(none.estimator().initialized());
  EXPECT_EQ(none.stats().poses_no_pixhawk_data, 1);

  LandingController att_only(cfg());  // attitude but no velocity: cannot predict
  for (int k = 0; k <= 250; ++k) att_only.onAttitude(k * 0.004, yawQ(0.0));
  att_only.onPose(1.001, sample6(1.0, r));
  EXPECT_FALSE(att_only.estimator().initialized());
  EXPECT_EQ(att_only.stats().poses_no_pixhawk_data, 1);
}

TEST(Controller, HighVarianceSampleNeverInitialises) {
  // 15 cm sigma at d ~ 3 m: limit max(5 cm, 0.03 * 3.04 m) = 9.1 cm -> rejected.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3));
  c.onPose(1.001, sample6(1.0, Vector3d(0.5, -0.2, 3.0), 0.15));
  EXPECT_FALSE(c.estimator().initialized());
  EXPECT_EQ(verdicts(c, Verdict::RejectVariance), 1);
}

TEST(Controller, DriftReinitOnlyAboveTheCommitHeight) {
  // After a first sample, 25 consistent samples jumped 0.4 m north (each 0.1 mm apart, so
  // the freeze check does not fire): 20 innovation rejects, then the 21st re-initialises -
  // but only when the sensor is above the commit height (0.35 m).
  auto jumped = [](LandingController& c, double depth) {
    feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -depth));
    c.onPose(1.001, sample6(1.0, Vector3d(0, 0, depth)));
    for (int i = 1; i <= 25; ++i) {
      const double t = 1.0 + i / 380.0;
      px4At(c, t, Vector3d(0, 0, -depth));
      c.onPose(t + 0.001, sample6(t, Vector3d(0.4 + 1e-4 * i, 0, depth)));
    }
  };
  LandingController hi(cfg());  // sensor 3.0 - 0.127 = 2.873 m above the pad
  jumped(hi, 3.0);
  EXPECT_EQ(verdicts(hi, Verdict::ReinitEstimator), 1);
  EXPECT_EQ(verdicts(hi, Verdict::RejectInnovation), 20);
  EXPECT_NEAR(hi.estimator().r().x(), 0.4025, 1e-3) << "follows the re-initialised track";

  LandingController lo(cfg());  // sensor 0.427 - 0.127 = 0.300 m above the pad
  jumped(lo, 0.427);
  EXPECT_EQ(verdicts(lo, Verdict::ReinitEstimator), 0);
  EXPECT_EQ(verdicts(lo, Verdict::RejectInnovation), 25);
  EXPECT_NEAR(lo.estimator().r().x(), 0.0, 1e-6) << "no re-init below the commit height";
}

// ---------------------------------------------------------------- bearing path

TEST(Controller, BearingBeforeAny6dofUsesTheConfiguredPadAltitude) {
  // Drone 10 m above the local origin; pad centre 3 m N, 4 m E; pad top at local z 0
  // (pad_altitude_from_home off), i.e. 10 m below the body. No 6DOF yet, so no pad heading:
  // the 1668 offset is not corrected and the ray is cut at the pad-top plane.
  //   1668 - sensor = (3.29, 4, 9.985) - (0, 0, 0.127) = (3.29, 4, 9.858)
  //   plane 10 - 0.127 = 9.873 below the sensor:
  //   r = (0, 0, 0.127) + (3.29, 4, 9.858) * 9.873 / 9.858 = (3.29501, 4.00609, 10.0)
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -10));
  c.onBearing(1.001, bearing1668(1.0, Vector3d(3, 4, 10)));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_NEAR(c.estimator().r().x(), 3.29501, 1e-4);
  EXPECT_NEAR(c.estimator().r().y(), 4.00609, 1e-4);
  EXPECT_NEAR(c.estimator().r().z(), 10.0, 1e-9);
  EXPECT_NEAR(c.estimator().time(), 0.997, 1e-12);
  EXPECT_EQ(c.stats().bearings_fused, 1);
}

TEST(Controller, BearingUsesThe6dofPadAltitudeAndHeadingOnceSeen) {
  // One 6DOF sample: pad centre (3, 4, 9.7) below a drone at local z -10, so the pad top
  // is at local z -0.3, not at the configured 0, and the pad heading is known. Three seconds
  // later the pilot engages: the stale estimate is discarded on SEARCH entry. A bearing
  // then initialises the estimate at the exact pad centre: height from the 6DOF pad
  // altitude, ray cut at 1668's own depth, 1668's offset (0.29, 0, -0.015) removed.
  LandingController c(cfg());
  c.onVehicleStatus(true, false);  // armed, flying in Position mode
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -10));
  c.onPose(1.001, sample6(1.0, Vector3d(3, 4, 9.7)));
  ASSERT_TRUE(c.estimator().initialized());
  feedPx4(c, 1.004, 4.0, Vector3d(0, 0, -10));
  c.onVehicleStatus(true, true);
  const TickOutput o = c.tick(4.0);
  ASSERT_EQ(o.state, State::SEARCH);
  ASSERT_FALSE(c.estimator().initialized()) << "stale estimate discarded on engagement";
  c.onBearing(4.001, bearing1668(4.0, Vector3d(3, 4, 9.7)));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_TRUE(c.estimator().r().isApprox(Vector3d(3, 4, 9.7), 1e-6)) << c.estimator().r().transpose();
}

TEST(Controller, BearingsAreDecimated) {
  // 1 s of 380 Hz bearings, at most one evaluated per 0.04 s: 25 (+/- 1), not 380.
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -10));
  for (int i = 0; i < 380; ++i) {
    const double t = 1.0 + i / 380.0;
    px4At(c, t, Vector3d(0, 0, -10));
    c.onBearing(t + 0.001, bearing1668(t, Vector3d(3, 4, 10)));
  }
  EXPECT_EQ(c.stats().bearings, 380);
  EXPECT_GE(c.stats().bearings_fused, 24);
  EXPECT_LE(c.stats().bearings_fused, 26);
}

TEST(Controller, BearingsStayFreshWhileTrackingSoTrackFallsBackToHoming) {
  // 6DOF and bearings together: TRACK, with bearings only checked, not fused. 6DOF then
  // stops and bearings go on: after lost_s (0.3 s) the FSM must go TRACK -> HOMING. (If
  // bearings were ignored while tracking, bearing_fresh would be false and it would RECOVER.)
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -3));
  c.onVehicleStatus(true, true);
  const Vector3d r(0.3, 0.2, 3.0);
  auto a = run(c, 1.0, 1.5, r, true, true);
  ASSERT_EQ(a.back().state, State::TRACK);
  EXPECT_GT(c.stats().bearings_accepted, 0);
  EXPECT_EQ(c.stats().bearings_fused, 0) << "not fused while 6DOF is trusted";
  auto b = run(c, 1.5, 2.2, r, false, true);
  std::vector<State> seen;
  for (const auto& o : b)
    if (o.state_changed) seen.push_back(o.state);
  ASSERT_FALSE(seen.empty());
  EXPECT_EQ(seen.front(), State::HOMING);
  EXPECT_EQ(b.back().state, State::HOMING);
  EXPECT_GT(c.stats().bearings_fused, 0);
}

// ---------------------------------------------------------------- tick

TEST(Controller, TickExtrapolatesTheEstimateWithoutAdvancingTheFilter) {
  // Drone flying north at 1 m/s over a static pad: r(1.097) = r(0.997) - (1, 0, 0) * 0.1.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  c.onPose(1.001, sample6(1.0, Vector3d(0.5, -0.2, 3.0)));
  feedPx4(c, 1.004, 1.096, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  const TickOutput o = c.tick(1.097);
  ASSERT_TRUE(o.r_valid);
  EXPECT_TRUE(o.r_N.isApprox(Vector3d(0.4, -0.2, 3.0), 1e-9)) << o.r_N.transpose();
  EXPECT_NEAR(c.estimator().time(), 0.997, 1e-12) << "tick must not advance the filter";
  // A sample stamped before the tick time is still predicted to its own time (1.085 - 3 ms).
  c.onPose(1.098, sample6(1.085, Vector3d(0.415, -0.2, 3.0)));
  EXPECT_NEAR(c.estimator().time(), 1.082, 1e-12);
  EXPECT_EQ(verdicts(c, Verdict::Accept), 2);
}

TEST(Controller, HoldFollowsTheDroneUntilOffboardThenLatchesWithYaw) {
  LandingController c(cfg());
  c.onAttitude(0.0, yawQ(0.5));
  c.onLocalPosition(0.0, lpAt(Vector3d(1, 2, -5), Vector3d::Zero(), 0.5));
  c.onVehicleStatus(true, false);  // armed, pilot in Position mode
  TickOutput o = c.tick(0.01);
  EXPECT_FALSE(o.velocity);
  ASSERT_TRUE(o.hold_valid);
  EXPECT_TRUE(o.hold_N.isApprox(Vector3d(1, 2, -5)));
  EXPECT_NEAR(o.yaw, 0.5, 1e-12);
  c.onLocalPosition(0.02, lpAt(Vector3d(1.5, 2, -5), Vector3d::Zero(), 0.6));
  o = c.tick(0.03);
  EXPECT_TRUE(o.hold_N.isApprox(Vector3d(1.5, 2, -5))) << "not in Offboard: the hold follows the drone";
  EXPECT_NEAR(o.yaw, 0.6, 1e-12);
  c.onVehicleStatus(true, true);  // engaged
  o = c.tick(0.05);
  EXPECT_EQ(o.state, State::SEARCH);
  EXPECT_TRUE(o.state_changed);
  EXPECT_TRUE(o.hold_N.isApprox(Vector3d(1.5, 2, -5)));
  c.onLocalPosition(0.06, lpAt(Vector3d(3, 3, -5), Vector3d::Zero(), 0.9));
  o = c.tick(0.07);
  EXPECT_FALSE(o.state_changed);
  EXPECT_TRUE(o.hold_N.isApprox(Vector3d(1.5, 2, -5))) << "in Offboard the hold is latched";
  EXPECT_NEAR(o.yaw, 0.6, 1e-12) << "yaw latched at engagement";
}

TEST(Controller, HoldRelatchesWhenVelocityControlEnds) {
  // TRACK (velocity) -> 6DOF lost, no bearing -> RECOVER (velocity climb) -> after 3 s
  // EXIT (hold): the hold is where the drone is then, not the SEARCH-time position; the
  // next tick sends PX4 Hold once.
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -3), Vector3d::Zero(), 0.3);
  c.onVehicleStatus(true, true);
  auto a = run(c, 1.0, 1.5, Vector3d(0.3, 0.2, 3.0), true, false, Vector3d(0, 0, -3), 0.3);
  ASSERT_EQ(a.back().state, State::TRACK);
  EXPECT_TRUE(a.back().velocity);
  // climbing during RECOVER; the drone ends up at (0, 0, -8)
  std::vector<TickOutput> outs;
  for (int k = 0; k < 250; ++k) {
    const double t = 1.5 + 0.02 * k;
    c.onAttitude(t, yawQ(0.3));
    c.onLocalPosition(t, lpAt(Vector3d(0, 0, -3 - 5.0 * k / 249.0), Vector3d(0, 0, -0.5), 0.3));
    outs.push_back(c.tick(t));
  }
  int exit_tick = -1;
  for (int k = 0; k < 250; ++k)
    if (outs[k].state_changed && outs[k].state == State::EXIT) exit_tick = k;
  ASSERT_GE(exit_tick, 0) << "RECOVER should time out into EXIT";
  const TickOutput& e = outs[exit_tick];
  EXPECT_FALSE(e.velocity);
  const double z_exit = -3 - 5.0 * exit_tick / 249.0;
  EXPECT_TRUE(e.hold_N.isApprox(Vector3d(0, 0, z_exit), 1e-9)) << e.hold_N.transpose();
  EXPECT_NEAR(e.yaw, 0.3, 1e-12);
  ASSERT_LT(exit_tick + 1, 250);
  ASSERT_TRUE(outs[exit_tick + 1].vehicle_command.has_value());
  EXPECT_EQ(*outs[exit_tick + 1].vehicle_command, Command::Kind::SetModeHold);
  EXPECT_EQ(outs[exit_tick + 1].state, State::IDLE);
}

TEST(Controller, EngagementDiscardsAStaleEstimateButKeepsAFreshOne) {
  const Vector3d r(0.3, 0.2, 3.0);
  LandingController stale(cfg());
  feedPx4(stale, 0.0, 1.0, Vector3d(0, 0, -3));
  stale.onPose(1.001, sample6(1.0, r));
  ASSERT_TRUE(stale.estimator().initialized());
  feedPx4(stale, 1.004, 3.0, Vector3d(0, 0, -3));
  stale.onVehicleStatus(true, true);
  const TickOutput o = stale.tick(3.0);  // estimate 2.0 s old > estimate_fresh_s 1.0
  EXPECT_EQ(o.state, State::SEARCH);
  EXPECT_FALSE(stale.estimator().initialized());
  EXPECT_FALSE(stale.gate().sixdofTrusted(3.0));
  EXPECT_EQ(stale.stats().estimator_resets, 1);

  LandingController fresh(cfg());
  feedPx4(fresh, 1.2, 2.948, Vector3d(0, 0, -3));
  fresh.onPose(2.951, sample6(2.95, r));
  ASSERT_TRUE(fresh.estimator().initialized());
  feedPx4(fresh, 2.952, 3.0, Vector3d(0, 0, -3));
  fresh.onVehicleStatus(true, true);
  EXPECT_EQ(fresh.tick(3.0).state, State::SEARCH);
  EXPECT_TRUE(fresh.estimator().initialized());
  EXPECT_EQ(fresh.stats().estimator_resets, 0);
  EXPECT_EQ(fresh.tick(3.02).state, State::TRACK) << "the kept estimate is still trusted";
}

// ---------------------------------------------------------------- PX4 inputs

TEST(Controller, VelocityResetCounterInflatesPadVelocityVariance) {
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3));
  c.onPose(1.001, sample6(1.0, Vector3d(0.5, -0.2, 3.0)));
  const double p0 = c.estimator().P()(3, 3);
  LocalPosition lp = lpAt(Vector3d(0, 0, -3));
  lp.vxy_reset_counter = 1;  // EKF velocity reset
  c.onLocalPosition(1.204, lp);
  EXPECT_NEAR(c.estimator().P()(3, 3) - p0, 0.3 * 0.3, 1e-9) << "reset_vel_inflation^2";
  c.onLocalPosition(1.208, lp);  // same counter: no second inflation
  EXPECT_NEAR(c.estimator().P()(3, 3) - p0, 0.3 * 0.3, 1e-9);
}

TEST(Controller, NonFinitePixhawkDataIsIgnored) {
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.1, Vector3d(0, 0, -3));
  c.onPose(1.101, sample6(1.1, Vector3d(0.5, -0.2, 3.0)));
  ASSERT_TRUE(c.estimator().initialized());
  feedPx4(c, 1.104, 1.2, Vector3d(0, 0, -3));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  c.onLocalPosition(1.204, lpAt(Vector3d(nan, 0, -3), Vector3d(nan, 0, 0)));
  c.onAttitude(1.204, Eigen::Quaterniond(nan, 0, 0, 0));
  const TickOutput o = c.tick(1.21);
  EXPECT_TRUE(o.hold_N.allFinite());
  ASSERT_TRUE(o.r_valid);
  EXPECT_TRUE(o.r_N.allFinite());
  c.onPose(1.211, sample6(1.21, Vector3d(0.5002, -0.2, 3.0)));  // 0.11 s after the first: no settle
  EXPECT_TRUE(c.estimator().r().allFinite());
  EXPECT_EQ(verdicts(c, Verdict::Accept), 2);
}

// ---------------------------------------------------------------- commands

TEST(Controller, DisarmIsRepeatedAtMostEveryCommandRepeatS) {
  // TRACK at the commit height (sensor 0.477 - 0.127 = 0.35 m, |e_xy| 1 cm, no drift)
  // -> COMMIT; land detected -> TOUCHDOWN, which asks for Disarm on every step. Over 2 s
  // of 50 Hz ticks the node sends it every 0.5 s: 4 or 5 commands, not 100. Meanwhile it
  // keeps commanding the commit descent: PX4 takes a position hold even slightly above the
  // drone as a take-off request, clears `landed` and then refuses to disarm.
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -0.477));
  c.onVehicleStatus(true, true);
  auto a = run(c, 1.0, 1.2, Vector3d(0.01, 0, 0.477), true, false, Vector3d(0, 0, -0.477));
  ASSERT_EQ(a.back().state, State::COMMIT);
  c.onLandDetected(true);
  int disarms = 0, ticks = 0;
  for (int k = 0; k < 100; ++k) {
    const TickOutput o = c.tick(1.3 + 0.02 * k);
    ++ticks;
    EXPECT_EQ(o.state, State::TOUCHDOWN);
    EXPECT_TRUE(o.velocity);
    EXPECT_TRUE(o.velocity_N.isApprox(Vector3d(0, 0, 0.35))) << "still pushing down onto the pad";
    if (o.vehicle_command && *o.vehicle_command == Command::Kind::Disarm) ++disarms;
  }
  EXPECT_EQ(ticks, 100);
  EXPECT_GE(disarms, 4);
  EXPECT_LE(disarms, 5);
}

// ---------------------------------------------------------------- final review (Tasks 9-10)
// Values that are latched and then go out of date, time that restarts, and blind flight.

TEST(Controller, ArmingInOffboardHoldsWhereTheDroneIsNotWhereItLastLanded) {
  // PX4 stays in Offboard after a landing disarms it. The drone is carried 7.2 m away and
  // armed again without leaving Offboard. A hold still latched at the old touchdown point
  // would make PX4 take off and fly there.
  LandingController c(cfg());
  px4At(c, 0.0, Vector3d(0, 0, -0.27), Vector3d::Zero(), 0.2);
  c.onVehicleStatus(true, true);
  EXPECT_TRUE(c.tick(0.02).hold_N.isApprox(Vector3d(0, 0, -0.27)));
  c.onVehicleStatus(false, true);  // disarmed by the landing, still in Offboard
  px4At(c, 0.04, Vector3d(-4, -6, -0.23), Vector3d::Zero(), 1.0);
  c.tick(0.05);
  c.onVehicleStatus(true, true);  // armed again
  const TickOutput o = c.tick(0.07);
  EXPECT_EQ(o.state, State::SEARCH);
  EXPECT_FALSE(o.velocity);
  EXPECT_TRUE(o.hold_N.isApprox(Vector3d(-4, -6, -0.23))) << o.hold_N.transpose();
  EXPECT_NEAR(o.yaw, 1.0, 1e-12);
}

TEST(Controller, EkfResetsMoveTheLatchedHoldAndYaw) {
  // Holding in Offboard when PX4's EKF resets its estimate by (+0.7 N, -0.4 E, +1.2 D) and
  // +0.1 rad. The drone has not moved, so the hold must move with the frame; the old
  // coordinates would send it 1.4 m away.
  LandingController c(cfg());
  px4At(c, 0.0, Vector3d(1, 2, -5), Vector3d::Zero(), 0.5);
  c.onVehicleStatus(true, true);
  c.tick(0.01);
  LocalPosition lp = lpAt(Vector3d(1.7, 1.6, -3.8), Vector3d::Zero(), 0.6);
  lp.xy_reset_counter = lp.z_reset_counter = lp.heading_reset_counter = 1;
  lp.delta_xy = Eigen::Vector2d(0.7, -0.4);
  lp.delta_z = 1.2;
  lp.delta_heading = 0.1;
  for (const double t : {0.02, 0.04}) {  // the second message has the same counters: no second shift
    c.onLocalPosition(t, lp);
    const TickOutput o = c.tick(t + 0.01);
    EXPECT_TRUE(o.hold_N.isApprox(Vector3d(1.7, 1.6, -3.8), 1e-12)) << o.hold_N.transpose();
    EXPECT_NEAR(o.yaw, 0.6, 1e-12);
  }
}

TEST(Controller, EkfHeightResetMovesThePadAltitude) {
  // 6DOF puts the pad top at local z -0.3 (drone at -10, pad 9.7 m below). A height reset of
  // +1.2 m puts the drone at -8.8, so the pad is at +0.9 and still 9.7 m below.
  LandingController c(cfg());
  c.onVehicleStatus(true, false);
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -10));
  c.onPose(1.001, sample6(1.0, Vector3d(3, 4, 9.7)));
  LocalPosition lp = lpAt(Vector3d(0, 0, -8.8));
  lp.z_reset_counter = 1;
  lp.delta_z = 1.2;
  c.onLocalPosition(1.004, lp);
  for (int k = 0; k < 749; ++k) {
    c.onAttitude(1.008 + 0.004 * k, yawQ(0.0));
    c.onLocalPosition(1.008 + 0.004 * k, lp);
  }
  c.onVehicleStatus(true, true);
  ASSERT_EQ(c.tick(4.0).state, State::SEARCH);  // the 3 s old estimate is discarded
  c.onBearing(4.001, bearing1668(4.0, Vector3d(3, 4, 9.7)));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_NEAR(c.estimator().r().z(), 9.7, 1e-6);
}

TEST(Controller, ClockGoingBackwardsStartsOver) {
  // A session is in COMMIT at t = 100. The sim world is restarted with the node left
  // running, so time restarts near 0 and the drone is 10 m up. Ages against the old session
  // are negative, i.e. "fresh": without a reset the node keeps committing to the ground with
  // no sensor data, and drops all new PX4 data as out of order.
  LandingController c(cfg());
  feedPx4(c, 99.0, 99.996, Vector3d(0, 0, -0.477));
  c.onVehicleStatus(true, true);
  const auto a = run(c, 100.0, 100.2, Vector3d(0.01, 0, 0.477), true, false, Vector3d(0, 0, -0.477));
  ASSERT_EQ(a.back().state, State::COMMIT);

  feedPx4(c, 5.0, 5.2, Vector3d(0, 0, -10));
  const TickOutput first = c.tick(5.2);
  EXPECT_EQ(first.state, State::SEARCH);
  EXPECT_TRUE(first.state_changed) << "the jump out of COMMIT must reach /landing/state";
  EXPECT_FALSE(first.velocity) << "no descent on the old session's estimate";
  EXPECT_TRUE(first.hold_N.isApprox(Vector3d(0, 0, -10)));
  EXPECT_FALSE(c.estimator().initialized());
  EXPECT_EQ(c.stats().clock_resets, 1);
  feedPx4(c, 5.204, 5.4, Vector3d(0, 0, -10));
  c.onPose(5.401, sample6(5.4, Vector3d(0.5, 0, 3.0)));
  EXPECT_TRUE(c.estimator().initialized()) << "the new session's samples are used";
}

TEST(Controller, BlindExtrapolationIntegratesTheVelocityHistory) {
  // Last sample at 1.000 (filter at 0.997), then blind. The drone flies north at 1 m/s
  // until 1.5, then stands still. By 2.0 it has moved 0.503 m, plus 2 mm for the 4 ms ramp
  // between the last two velocities: r = 0.8 - 0.505 = 0.295. The latest velocity (0) times
  // the whole gap would say it never moved.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  c.onPose(1.001, sample6(1.0, Vector3d(0.8, -0.2, 3.0)));
  feedPx4(c, 1.004, 1.5, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  feedPx4(c, 1.504, 2.0, Vector3d(0, 0, -3));
  const TickOutput o = c.tick(2.0);
  ASSERT_TRUE(o.r_valid);
  EXPECT_NEAR(o.r_N.x(), 0.295, 1e-6);
  EXPECT_NEAR(o.r_N.y(), -0.2, 1e-9);
  EXPECT_NEAR(o.r_N.z(), 3.0, 1e-9);
}

TEST(Controller, NoEstimateWhenTheVelocityHistoryDoesNotReachBackToNow) {
  // PX4 data stops for longer than the 2 s history, then one velocity arrives, stamped 50 ms
  // ahead of the tick (a clock step inside the tolerance). The displacement at "now" is
  // unknown, so there is no estimate; it must not be read anyway.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  c.onPose(1.001, sample6(1.0, Vector3d(0.8, -0.2, 3.0)));
  ASSERT_TRUE(c.tick(1.002).r_valid);
  feedPx4(c, 4.0, 4.0, Vector3d(0, 0, -3), Vector3d(1, 0, 0));
  EXPECT_FALSE(c.tick(3.95).r_valid);
  EXPECT_TRUE(c.tick(4.0).r_valid) << "known again as soon as the clock is back in the history";
}

TEST(Controller, SampleAfterAGapDoesNotInventAPadVelocity) {
  // 0.15 s without samples, in which the drone flies at 2 m/s until 1.1 and then stops:
  // displacement from 0.997 = 2 * 0.103 + 0.004 = 0.210, so the next sample is at
  // 0.8 - 0.21 = 0.59. Predicting the gap with the final velocity (0) instead puts the whole
  // 0.21 m down to a moving pad (about -1.3 m/s), which the controller then follows.
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -3), Vector3d(2, 0, 0));
  c.onPose(1.001, sample6(1.0, Vector3d(0.8, 0, 3.0)));
  feedPx4(c, 1.004, 1.1, Vector3d(0, 0, -3), Vector3d(2, 0, 0));
  feedPx4(c, 1.104, 1.148, Vector3d(0, 0, -3));
  c.onPose(1.151, sample6(1.15, Vector3d(0.59, 0, 3.0)));
  ASSERT_EQ(verdicts(c, Verdict::Accept), 2);
  EXPECT_NEAR(c.estimator().vPad().x(), 0.0, 0.02);
}

TEST(Controller, BearingBeforeAny6dofUsesTheHomeAltitude) {
  // process.md §5: until 6DOF is seen, pad altitude = home altitude. The EKF height drifted
  // to +0.8 between boot and take-off, so home is at local z 0.8, and the pad top is 0.187 m
  // below the body's resting height: z = 0.987. At z = -9.2 that is 10.187 m below the body.
  ControllerConfig k = cfg();
  k.pad_altitude_from_home = true;
  k.pad_below_home_m = 0.187;
  LandingController c(k);
  c.onLandDetected(true);
  feedPx4(c, 0.0, 0.5, Vector3d(0, 0, 0.8));
  c.onVehicleStatus(true, false);  // arms on the ground: home
  c.onLandDetected(false);
  feedPx4(c, 0.504, 1.0, Vector3d(0, 0, -9.2));
  c.onBearing(1.001, bearing1668(1.0, Vector3d(3, 4, 10.187)));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_NEAR(c.estimator().r().z(), 10.187, 1e-9);
}

TEST(Controller, BearingIsRejectedWhileThePadAltitudeIsUnknown) {
  // The node was started in flight: it never saw the drone arm on the ground, so there is no
  // home altitude, and a bearing alone says nothing about distance.
  ControllerConfig k = cfg();
  k.pad_altitude_from_home = true;
  LandingController c(k);
  c.onVehicleStatus(true, false);
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -10));
  c.onBearing(1.001, bearing1668(1.0, Vector3d(3, 4, 10)));
  EXPECT_FALSE(c.estimator().initialized());
  EXPECT_EQ(c.stats().bearings_rejected, 1);
}

TEST(Controller, ArmingForgetsThePadAltitudeOfThePreviousFlight) {
  // Flight 1 sees 6DOF: pad top at local z -0.3. Between flights the EKF height drifts by
  // 1 m, and flight 2 arms at z 0.9 (home, pad level). At z -9.1 the pad is 10 m below, not
  // the 8.8 m the old pad altitude would give.
  ControllerConfig k = cfg();
  k.pad_altitude_from_home = true;
  LandingController c(k);
  c.onLandDetected(true);
  feedPx4(c, 0.0, 0.2, Vector3d(0, 0, 0));
  c.onVehicleStatus(true, false);
  c.onLandDetected(false);
  feedPx4(c, 0.204, 1.0, Vector3d(0, 0, -10));
  c.onPose(1.001, sample6(1.0, Vector3d(3, 4, 9.7)));
  ASSERT_TRUE(c.estimator().initialized());
  c.onLandDetected(true);
  c.onVehicleStatus(false, false);
  feedPx4(c, 1.004, 2.0, Vector3d(0, 0, 0.9));
  c.onVehicleStatus(true, false);
  c.onLandDetected(false);
  feedPx4(c, 2.004, 4.0, Vector3d(0, 0, -9.1));
  c.onVehicleStatus(true, true);
  ASSERT_EQ(c.tick(4.0).state, State::SEARCH);
  c.onBearing(4.001, bearing1668(4.0, Vector3d(3, 4, 10)));
  ASSERT_TRUE(c.estimator().initialized());
  EXPECT_NEAR(c.estimator().r().z(), 10.0, 1e-6);
}

TEST(Controller, BearingThatArrivesBeforeItsPx4DataDoesNotUseUpTheSlot) {
  // PX4 data is 25 ms old (the buffers bridge 20 ms), so the first bearing cannot be used.
  // The next frame, 2.6 ms later, can; it must not be skipped as "too soon after the last".
  LandingController c(cfg());
  feedPx4(c, 0.0, 1.0, Vector3d(0, 0, -10));
  c.onBearing(1.029, bearing1668(1.028, Vector3d(3, 4, 10)));
  EXPECT_EQ(c.stats().bearings_fused, 0);
  px4At(c, 1.030, Vector3d(0, 0, -10));
  c.onBearing(1.0316, bearing1668(1.0306, Vector3d(3, 4, 10)));
  EXPECT_EQ(c.stats().bearings_fused, 1);
}

TEST(Controller, HomingRecoversHalfASecondAfterTheLastBearing) {
  // process.md §8: HOMING -> RECOVER when 1668 is lost for 0.5 s (plus the 0.1 s for which
  // the last bearing still counts as current, plus one tick).
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -10));
  c.onVehicleStatus(true, true);
  const Vector3d r(0.3, 0.2, 10.0), p(0, 0, -10);
  ASSERT_EQ(run(c, 1.0, 1.5, r, false, true, p).back().state, State::HOMING);
  const auto b = run(c, 1.5, 2.8, r, false, false, p);
  int k = 0;
  while (k < static_cast<int>(b.size()) && b[k].state != State::RECOVER) ++k;
  ASSERT_LT(k, static_cast<int>(b.size()));
  EXPECT_GE(0.02 * k, 0.48);
  EXPECT_LE(0.02 * k, 0.64);
}

TEST(Controller, LosingBothSensorsGoesStraightToRecover) {
  // process.md §8: TRACK -> RECOVER when 6DOF and 1668 are both lost: climb once 6DOF has
  // been gone for lost_s (0.3 s), not after a detour through HOMING.
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -3));
  c.onVehicleStatus(true, true);
  const Vector3d r(0.3, 0.2, 3.0);
  ASSERT_EQ(run(c, 1.0, 1.5, r, true, true).back().state, State::TRACK);
  const auto b = run(c, 1.5, 2.2, r, false, false);
  int k = 0;
  while (k < static_cast<int>(b.size()) && !b[k].state_changed) ++k;
  ASSERT_LT(k, static_cast<int>(b.size()));
  EXPECT_EQ(b[k].state, State::RECOVER);
  EXPECT_NEAR(0.02 * k, 0.3, 0.03);
  EXPECT_LT(b[k].velocity_N.z(), 0.0) << "climbing";
}

TEST(Controller, NoStaleHoldWhenThePositionIsInvalidAsVelocityControlEnds) {
  // Engaged at (0, 0, -3); by the time velocity control ends (RECOVER -> EXIT, ~3.3 s after
  // the last sample) the drone is at (5, 0, -8) and PX4's position is invalid. The old hold
  // point is 7 m away: command zero velocity until a position is available, then hold there.
  LandingController c(cfg());
  feedPx4(c, 0.0, 0.996, Vector3d(0, 0, -3));
  c.onVehicleStatus(true, true);
  ASSERT_TRUE(run(c, 1.0, 1.5, Vector3d(0.3, 0.2, 3.0), true, false).back().velocity);
  const Vector3d p(5, 0, -8);
  bool exited = false;
  TickOutput o;
  for (int k = 0; k < 250; ++k) {
    const double t = 1.5 + 0.02 * k;
    LocalPosition lp = lpAt(p);
    lp.xy_valid = lp.z_valid = k >= 200;  // position invalid from 1.5 s to 5.5 s
    c.onAttitude(t, yawQ(0.0));
    c.onLocalPosition(t, lp);
    o = c.tick(t);
    exited = exited || o.state == State::EXIT;
    if (!exited) continue;
    if (k < 200) {
      EXPECT_TRUE(o.velocity && o.velocity_N.isZero()) << "t = " << t;
    } else {
      EXPECT_FALSE(o.velocity);
      EXPECT_TRUE(o.hold_N.isApprox(p)) << "t = " << t << ": " << o.hold_N.transpose();
    }
  }
  EXPECT_TRUE(exited);
}

TEST(Controller, Px4HoldIsRequestedAgainUntilPx4LeavesOffboard) {
  // /fmu/in is best effort, so the one SetModeHold of EXIT can be lost. SEARCH times out
  // after 1 s here; PX4 stays in Offboard until 3.2 s: requests at ~1.04, 1.54, 2.04, 2.54,
  // 3.04. Once PX4 has left Offboard, none.
  ControllerConfig k = cfg();
  k.fsm.search_timeout_s = 1.0;
  LandingController c(k);
  px4At(c, 0.0, Vector3d(0, 0, -5));
  c.onVehicleStatus(true, true);
  int sent = 0;
  for (int i = 1; i <= 160; ++i) {
    px4At(c, 0.02 * i, Vector3d(0, 0, -5));
    const TickOutput o = c.tick(0.02 * i);
    if (o.vehicle_command) {
      EXPECT_EQ(*o.vehicle_command, Command::Kind::SetModeHold);
      ++sent;
    }
  }
  EXPECT_GE(sent, 4);
  EXPECT_LE(sent, 5);
  c.onVehicleStatus(true, false);
  for (int i = 161; i <= 220; ++i) EXPECT_FALSE(c.tick(0.02 * i).vehicle_command.has_value());
}

// ---------------------------------------------------------------- GPS approach
namespace {
using landing_core::ApproachCommand;
using landing_core::ApproachState;

ControllerConfig approachCfg() {
  ControllerConfig k = cfg();                // pad top at local z = 0
  k.approach.pad_lat_deg = 15.42788378;      // 60 m north, 20 m east of the origin
  k.approach.pad_lon_deg = 73.98171869;
  return k;
}

LocalPosition globalAt(const Vector3d& p, const Vector3d& v = Vector3d::Zero()) {
  LocalPosition lp = lpAt(p, v);
  lp.xy_global = lp.z_global = true;
  lp.ref_lat_deg = 15.42734419;
  lp.ref_lon_deg = 73.9815321;
  lp.ref_alt_m = 121.0;
  lp.eph_m = 0.8;
  return lp;
}

// 50 Hz over (t0, t1]: attitude, position, PX4 status (Hold) and tick. Returns the ticks.
std::vector<TickOutput> hold(LandingController& c, double t0, double t1, const Vector3d& p, bool position = true,
                             bool status = true) {
  std::vector<TickOutput> outs;
  for (int k = 1; t0 + 0.02 * k <= t1 + 1e-9; ++k) {
    const double t = t0 + 0.02 * k;
    c.onAttitude(t, yawQ(0.0));
    if (position) c.onLocalPosition(t, globalAt(p));
    if (status) c.onVehicleStatus(true, false, true);
    outs.push_back(c.tick(t));
  }
  return outs;
}

int commands(const std::vector<TickOutput>& outs) {
  int n = 0;
  for (const auto& o : outs) n += o.approach_command.has_value();
  return n;
}
const Vector3d kStart(0, 0, -10), kAbovePad(60, 20, -10);
}  // namespace

TEST(Controller, WithoutAStartCommandTheApproachSendsNothing) {
  LandingController c(approachCfg());
  for (const auto& o : hold(c, 0.0, 5.0, kStart)) {
    EXPECT_FALSE(o.approach_command || o.vehicle_command);
    EXPECT_EQ(o.approach_state, ApproachState::OFF);
    EXPECT_FALSE(o.approach_changed);
  }
}

TEST(Controller, ApproachAltitudeUsesThePadAltitudeOfTheHomingStage) {
  // Home is latched at local z 0.8. A height reset of -1.5 m in flight moves it to -0.7, so the pad top
  // (0.5 m below the body at rest) is at -0.2: fly to 121 + 0.2 + 10 = 131.2 m above sea level.
  ControllerConfig k = approachCfg();
  k.pad_altitude_from_home = true;
  k.pad_below_home_m = 0.5;
  LandingController c(k);
  c.onLandDetected(true);
  c.onLocalPosition(0.0, globalAt(Vector3d(0, 0, 0.8)));
  c.onVehicleStatus(true, false, true);
  c.onLandDetected(false);
  hold(c, 0.0, 1.0, Vector3d(0, 0, -9.2));
  LocalPosition lp = globalAt(Vector3d(0, 0, -10.7));
  lp.z_reset_counter = 1;
  lp.delta_z = -1.5;
  c.onLocalPosition(1.02, lp);
  ASSERT_EQ(c.startApproach(1.02), "");
  const TickOutput o = c.tick(1.02);
  ASSERT_TRUE(o.approach_command);
  EXPECT_EQ(o.approach_command->kind, ApproachCommand::Kind::FlyTo);
  EXPECT_NEAR(o.approach_command->alt_amsl_m, 131.2, 1e-9);
  EXPECT_TRUE(o.approach_changed);
  EXPECT_EQ(o.approach_state, ApproachState::FLY_TO_PAD);
}

TEST(Controller, ApproachHandsOverToTheLandingFsm) {
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  EXPECT_EQ(commands(hold(c, 0.5, 1.0, kStart)), 1);
  c.onPx4Target({15.42788378, 73.98171869, 131.0f});  // PX4 confirms our target
  const auto outs = hold(c, 1.0, 2.1, kAbovePad);
  ASSERT_TRUE(outs.back().approach_state == ApproachState::HANDOVER);
  EXPECT_EQ(outs.back().state, State::IDLE);
  c.onVehicleStatus(true, true, false);  // PX4 accepted Offboard
  const TickOutput o = c.tick(2.12);
  EXPECT_EQ(o.approach_state, ApproachState::OFF);
  EXPECT_EQ(o.state, State::SEARCH);
  EXPECT_FALSE(o.approach_command);
}

TEST(Controller, StalePx4StatusEndsTheApproachSilently) {
  // The last status said Hold, then the link dropped. The pilot may be flying by now.
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  hold(c, 0.5, 1.0, kStart);
  const auto outs = hold(c, 1.0, 20.0, kStart, true, false);
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.back().approach_state, ApproachState::OFF);
  EXPECT_NE(c.startApproach(20.0).find("not in Hold"), std::string::npos);
}

TEST(Controller, StalePositionStopsTheApproach) {
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  hold(c, 0.5, 1.0, kStart);
  const auto outs = hold(c, 1.0, 4.0, kStart, false, true);
  ASSERT_EQ(commands(outs), 1);
  for (const auto& o : outs) {
    if (o.approach_command) {
      EXPECT_EQ(o.approach_command->kind, ApproachCommand::Kind::Stop);
    }
  }
  EXPECT_EQ(outs.back().approach_state, ApproachState::OFF);
}

TEST(Controller, ClockResetEndsTheApproachAndSaysSo) {
  LandingController c(approachCfg());
  hold(c, 100.0, 100.5, kStart);
  ASSERT_EQ(c.startApproach(100.5), "");
  hold(c, 100.5, 101.0, kStart);
  const auto outs = hold(c, 5.0, 6.0, kStart);  // the sim world was restarted
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.front().approach_state, ApproachState::OFF);
  EXPECT_TRUE(outs.front().approach_changed);
  EXPECT_NE(outs.front().approach_reason.find("clock"), std::string::npos);
}

TEST(Controller, AnApproachThatEndsAtOnceIsStillReported) {
  // Accepted, and the pilot takes over before the next tick. The operator must hear that nothing flies.
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  c.onVehicleStatus(true, false, false);
  const TickOutput o = c.tick(0.52);
  EXPECT_FALSE(o.approach_command);
  EXPECT_EQ(o.approach_state, ApproachState::OFF);
  EXPECT_TRUE(o.approach_changed);
  EXPECT_NE(o.approach_reason.find("not in Hold"), std::string::npos);
}

TEST(Controller, AnotherPx4TargetEndsTheApproachSilently) {
  // The operator pressed Pause in QGC 0.5 m from the pad. PX4 stays in Hold, but it reports a new target.
  LandingController c(approachCfg());
  c.onPx4Target({15.42734419, 73.9815321, 131.0f});
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  EXPECT_EQ(commands(hold(c, 0.5, 1.0, kStart)), 1);
  c.onPx4Target({15.42788378, 73.98171869, 131.0f});  // ours
  EXPECT_EQ(hold(c, 1.0, 1.5, kStart).back().approach_state, ApproachState::FLY_TO_PAD);
  c.onPx4Target({15.42787930, 73.98171869, 131.0f});
  const auto outs = hold(c, 1.5, 10.0, Vector3d(59.5, 20, -10));
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.front().approach_state, ApproachState::OFF);
  EXPECT_NE(outs.front().approach_reason.find("another target"), std::string::npos);
}

TEST(Controller, ALostLinkNeverSendsAStop) {
  // Everything stops at once, and the last message was a status. The position is then the first to be too
  // old, while that status still says Hold. The pilot may be flying by now.
  LandingController c(approachCfg());
  hold(c, 0.0, 0.5, kStart);
  ASSERT_EQ(c.startApproach(0.5), "");
  hold(c, 0.5, 1.0, kStart);
  hold(c, 1.0, 1.02, kStart, false, true);
  const auto outs = hold(c, 1.02, 5.0, kStart, false, false);
  EXPECT_EQ(commands(outs), 0);
  EXPECT_EQ(outs.back().approach_state, ApproachState::OFF);
}
