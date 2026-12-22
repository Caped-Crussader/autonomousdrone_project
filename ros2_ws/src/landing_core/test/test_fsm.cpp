// LandingFsm tests (plan Task 6, process.md §8): one per transition, plus pinned behaviours.
//
// Evaluation order inside step(): transitions out of the current state first, then the
// command for the resulting state (so the step that enters RECOVER already climbs).
// EXIT is visible for one step (holding); the following step emits SetModeHold and
// returns to IDLE.
#include <gtest/gtest.h>

#include "landing_core/fsm.hpp"

using landing_core::Command;
using landing_core::FsmConfig;
using landing_core::FsmInputs;
using landing_core::LandingFsm;
using landing_core::State;

namespace {

constexpr double kDt = 0.02;  // 50 Hz control loop

// Armed, in Offboard, nothing seen yet, 3 m above the pad.
FsmInputs base(double t) {
  FsmInputs in;
  in.t = t;
  in.armed = true;
  in.offboard_active = true;
  in.landed = false;
  in.sixdof_trusted = false;
  in.bearing_fresh = false;
  in.estimate_valid = false;
  in.estimate_age_s = 10.0;
  in.r_N = Eigen::Vector3d(0, 0, 3);
  in.v_pad_N = Eigen::Vector3d::Zero();
  in.v_drone_N = Eigen::Vector3d::Zero();
  in.h_sensor = 3.0;
  return in;
}

FsmInputs withSixdof(FsmInputs in, double ex = 0.0, double ey = 0.0, double h = 3.0) {
  in.sixdof_trusted = true;
  in.estimate_valid = true;
  in.estimate_age_s = 0.0;
  in.r_N = Eigen::Vector3d(ex, ey, h + 0.127);
  in.h_sensor = h;
  return in;
}

FsmInputs withBearing(FsmInputs in, double ex = 0.0, double ey = 0.0, double h = 8.0) {
  in.bearing_fresh = true;
  in.estimate_valid = true;
  in.estimate_age_s = 0.0;
  in.r_N = Eigen::Vector3d(ex, ey, h + 0.127);
  in.h_sensor = h;
  return in;
}

// Drive a fresh FSM into the requested state; returns the time of the last step.
double driveTo(LandingFsm& f, State target) {
  double t = 0.0;
  f.step(base(t));  // IDLE -> SEARCH
  EXPECT_EQ(f.state(), State::SEARCH);
  if (target == State::SEARCH) return t;
  if (target == State::HOMING) {
    t += kDt;
    f.step(withBearing(base(t)));
    EXPECT_EQ(f.state(), State::HOMING);
    return t;
  }
  t += kDt;
  f.step(withSixdof(base(t)));
  EXPECT_EQ(f.state(), State::TRACK);
  if (target == State::TRACK) return t;
  if (target == State::RECOVER) {
    t += kDt;
    f.step(base(t));
    EXPECT_EQ(f.state(), State::RECOVER);
    return t;
  }
  if (target == State::COMMIT || target == State::TOUCHDOWN) {
    t += kDt;
    f.step(withSixdof(base(t), 0.01, 0.0, 0.36));
    EXPECT_EQ(f.state(), State::COMMIT);
    if (target == State::COMMIT) return t;
    t += kDt;
    FsmInputs in = base(t);
    in.landed = true;
    f.step(in);
    EXPECT_EQ(f.state(), State::TOUCHDOWN);
    return t;
  }
  ADD_FAILURE() << "driveTo: unsupported target";
  return t;
}

}  // namespace

// ---------------------------------------------------------------- engage / mode loss

TEST(Fsm, StartsIdleAndHolds) {
  LandingFsm f{FsmConfig{}};
  EXPECT_EQ(f.state(), State::IDLE);
  FsmInputs in = base(0.0);
  in.offboard_active = false;
  EXPECT_EQ(f.step(in).kind, Command::Kind::HoldPosition);
  EXPECT_EQ(f.state(), State::IDLE);
}

TEST(Fsm, EngageOnlyWhenArmedAndOffboard) {
  LandingFsm f{FsmConfig{}};
  FsmInputs in = base(0.0);
  in.offboard_active = false;
  f.step(in);
  EXPECT_EQ(f.state(), State::IDLE);
  in = base(kDt);
  in.armed = false;
  f.step(in);
  EXPECT_EQ(f.state(), State::IDLE);
  const Command c = f.step(base(2 * kDt));
  EXPECT_EQ(f.state(), State::SEARCH);
  EXPECT_EQ(c.kind, Command::Kind::HoldPosition);
}

TEST(Fsm, ModeLossResetsToIdle) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t + kDt));
  in.offboard_active = false;
  const Command c = f.step(in);
  EXPECT_EQ(f.state(), State::IDLE);
  EXPECT_EQ(c.kind, Command::Kind::HoldPosition);
}

TEST(Fsm, ModeLossFromEveryActiveState) {
  // TOUCHDOWN included (final review #4): "leaving Offboard for any reason -> IDLE"
  // (process.md §8); a pilot taking over after a false/brief `landed` must not get disarms.
  for (State s : {State::SEARCH, State::HOMING, State::TRACK, State::RECOVER, State::COMMIT, State::TOUCHDOWN}) {
    for (bool lose_offboard : {true, false}) {
      LandingFsm f{FsmConfig{}};
      const double t = driveTo(f, s);
      FsmInputs in = base(t + kDt);
      if (lose_offboard) {
        in.offboard_active = false;
      } else {
        in.armed = false;
      }
      EXPECT_EQ(f.step(in).kind, Command::Kind::HoldPosition) << landing_core::toString(s);
      EXPECT_EQ(f.state(), State::IDLE) << landing_core::toString(s) << " lose_offboard=" << lose_offboard;
    }
  }
}

// ---------------------------------------------------------------- SEARCH

TEST(Fsm, SearchToTrackOnSixdof) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::SEARCH);
  f.step(withSixdof(base(t + kDt)));
  EXPECT_EQ(f.state(), State::TRACK);
}

TEST(Fsm, SearchToHomingOnBearing) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::SEARCH);
  f.step(withBearing(base(t + kDt)));
  EXPECT_EQ(f.state(), State::HOMING);
}

TEST(Fsm, SearchPrefersSixdofOverBearing) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::SEARCH);
  FsmInputs in = withSixdof(base(t + kDt));
  in.bearing_fresh = true;
  f.step(in);
  EXPECT_EQ(f.state(), State::TRACK);
}

TEST(Fsm, SearchTimeout) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::SEARCH);
  const double t0 = t;
  while (t < t0 + 29.9) {
    t += kDt;
    EXPECT_EQ(f.step(base(t)).kind, Command::Kind::HoldPosition);
    ASSERT_EQ(f.state(), State::SEARCH) << "t=" << t;
  }
  f.step(base(t0 + 30.05));
  EXPECT_EQ(f.state(), State::EXIT);
}

// ---------------------------------------------------------------- HOMING

TEST(Fsm, HomingToTrackOnSixdof) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::HOMING);
  f.step(withSixdof(base(t + kDt)));
  EXPECT_EQ(f.state(), State::TRACK);
}

TEST(Fsm, HomingToRecoverWhenBearingLost) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::HOMING);
  const double t_last = t;
  while (t < t_last + 0.48) {
    t += kDt;
    f.step(base(t));
    ASSERT_EQ(f.state(), State::HOMING) << "t-t_last=" << t - t_last;
  }
  f.step(base(t_last + 0.51));
  EXPECT_EQ(f.state(), State::RECOVER);
}

TEST(Fsm, HomingFloorTimeout) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::HOMING);
  const double t0 = t + kDt;
  for (t = t0; t < t0 + 10.0; t += kDt) {
    f.step(withBearing(base(t), 0.0, 0.0, 5.1));
    ASSERT_EQ(f.state(), State::HOMING) << "t-t0=" << t - t0;
  }
  f.step(withBearing(base(t0 + 10.1), 0.0, 0.0, 5.1));
  EXPECT_EQ(f.state(), State::EXIT);
  const Command c = f.step(withBearing(base(t0 + 10.1 + kDt), 0.0, 0.0, 5.1));
  EXPECT_EQ(c.kind, Command::Kind::SetModeHold);
  EXPECT_EQ(f.state(), State::IDLE);
}

TEST(Fsm, HomingFloorTimerResetsAboveFloor) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::HOMING);
  for (int i = 0; i < 400; ++i) f.step(withBearing(base(t += kDt), 0.0, 0.0, 5.1));  // 8 s at floor
  f.step(withBearing(base(t += kDt), 0.0, 0.0, 6.0));                                // back above
  for (int i = 0; i < 400; ++i) f.step(withBearing(base(t += kDt), 0.0, 0.0, 5.1));  // 8 s again
  EXPECT_EQ(f.state(), State::HOMING);
}

TEST(Fsm, HomingDescendsInsideConeAboveFloor) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::HOMING);
  // h = 8: cone = max(0.08, 1.6) = 1.6; e = 0.5 inside; v_z = min(1.0, 0.3*3 + 0.2) = 1.0
  Command c = f.step(withBearing(base(t + kDt), 0.5, 0.0, 8.0));
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_NEAR(c.v_N.z(), 1.0, 1e-12);
  // h = 5.5: v_z = 0.3*0.5 + 0.2 = 0.35
  c = f.step(withBearing(base(t + 2 * kDt), 0.0, 0.0, 5.5));
  EXPECT_NEAR(c.v_N.z(), 0.35, 1e-12);
  // At the floor: no bearing-only descent.
  c = f.step(withBearing(base(t + 3 * kDt), 0.0, 0.0, 5.0));
  EXPECT_NEAR(c.v_N.z(), 0.0, 1e-12);
  // Outside the cone: hold altitude.
  c = f.step(withBearing(base(t + 4 * kDt), 2.0, 0.0, 8.0));
  EXPECT_NEAR(c.v_N.z(), 0.0, 1e-12);
}

// ---------------------------------------------------------------- TRACK

TEST(Fsm, TrackToHomingWhenSixdofLostBearingFresh) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  f.step(withBearing(base(t + kDt)));
  EXPECT_EQ(f.state(), State::HOMING);
}

TEST(Fsm, NoDescentWhenUntrusted) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  FsmInputs in = base(t + kDt);  // sixdof_trusted = false, bearing_fresh = false
  in.estimate_valid = true;
  in.estimate_age_s = 0.05;
  const Command c = f.step(in);
  EXPECT_EQ(f.state(), State::RECOVER);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_LT(c.v_N.z(), 0.0);
  EXPECT_NEAR(c.v_N.z(), -0.5, 1e-12);
}

TEST(Fsm, NoDescentOnStaleEstimateWhileStillTrusted) {
  // Final review #2 (Review Focus #3): sixdof_trusted stays true for lost_s (0.3 s) after
  // the last accepted sample, e.g. while a DEGRADE's variance ramp is rejecting everything.
  // The drone must stop descending as soon as the estimate is not fresh (age 0.1 s here,
  // well past the 0.06 s descent_fresh_s default), even before TRACK is left.
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t += kDt), 0.0, 0.0, 3.0);
  in.estimate_age_s = 0.1;
  Command c = f.step(in);
  EXPECT_EQ(f.state(), State::TRACK);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_EQ(c.v_N.z(), 0.0);
  in = withSixdof(base(t += kDt), 0.0, 0.0, 3.0);
  in.estimate_age_s = 0.03;  // fresh again -> normal descent
  c = f.step(in);
  EXPECT_NEAR(c.v_N.z(), 0.8, 1e-12);

  // HOMING the same way (a bearing estimate that has stopped updating).
  LandingFsm g{FsmConfig{}};
  double tg = driveTo(g, State::HOMING);
  FsmInputs hb = withBearing(base(tg += kDt), 0.0, 0.0, 8.0);
  hb.estimate_age_s = 0.1;
  c = g.step(hb);
  EXPECT_EQ(g.state(), State::HOMING);
  EXPECT_EQ(c.v_N.z(), 0.0);
}

TEST(Fsm, TrackHoldsAltitudeWhileDrifting) {
  // Final review #3, process.md §8: TRACK descends only inside the cone AND while
  // |v_rel_xy| is small (default limit 0.3 m/s); otherwise hold altitude and re-centre.
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t += kDt), 0.0, 0.0, 2.0);  // centred: inside the cone
  in.v_drone_N = Eigen::Vector3d(0.4, 0.0, 0.0);              // drifting 0.4 m/s vs the pad
  Command c = f.step(in);
  EXPECT_EQ(f.state(), State::TRACK);
  EXPECT_EQ(c.v_N.z(), 0.0);
  in = withSixdof(base(t += kDt), 0.0, 0.0, 2.0);
  in.v_drone_N = Eigen::Vector3d(0.2, 0.0, 0.0);              // small relative velocity
  c = f.step(in);
  EXPECT_GT(c.v_N.z(), 0.0);
  // Relative to a moving pad: drone matching the pad's 2 m/s is "not drifting".
  in = withSixdof(base(t += kDt), 0.0, 0.0, 2.0);
  in.v_pad_N = Eigen::Vector3d(0.0, 2.0, 0.0);
  in.v_drone_N = Eigen::Vector3d(0.0, 1.9, 0.0);
  c = f.step(in);
  EXPECT_GT(c.v_N.z(), 0.0);
}

TEST(Fsm, ConeGateHoldsAltitude) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  const Command c = f.step(withSixdof(base(t + kDt), 0.3, 0.4, 2.0));  // |e| = 0.5 > 0.4
  EXPECT_EQ(f.state(), State::TRACK);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_EQ(c.v_N.z(), 0.0);
}

TEST(Fsm, TrackDescentProfile) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  // h = 3: clamp(0.5*(3-0.35), 0.1, 0.8) = 0.8
  Command c = f.step(withSixdof(base(t + kDt), 0.0, 0.0, 3.0));
  EXPECT_NEAR(c.v_N.z(), 0.8, 1e-12);
  // h = 1: 0.5*0.65 = 0.325
  c = f.step(withSixdof(base(t + 2 * kDt), 0.0, 0.0, 1.0));
  EXPECT_NEAR(c.v_N.z(), 0.325, 1e-12);
  // h = 0.40: 0.025 -> clamped to 0.1
  c = f.step(withSixdof(base(t + 3 * kDt), 0.06, 0.0, 0.40));
  EXPECT_NEAR(c.v_N.z(), 0.1, 1e-12);
}

TEST(Fsm, TrackFloorAtCommitHeight) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  // h = 0.37, |e| = 0.06: inside the cone (0.08) but not inside the commit radius (0.04).
  const Command c = f.step(withSixdof(base(t + kDt), 0.06, 0.0, 0.37));
  EXPECT_EQ(f.state(), State::TRACK);
  EXPECT_EQ(c.v_N.z(), 0.0);
}

TEST(Fsm, CommitEntry) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t + kDt), 0.03, 0.0, 0.36);
  in.v_drone_N = Eigen::Vector3d(0.05, 0.0, 0.0);  // v_rel = 0.05
  const Command c = f.step(in);
  EXPECT_EQ(f.state(), State::COMMIT);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_NEAR(c.v_N.z(), 0.35, 1e-12);
}

TEST(Fsm, NoCommitOnStaleEstimate) {
  // COMMIT has no abort, so it must never be entered on stale data. sixdof_trusted lingers
  // 0.3 s after the last accepted sample (e.g. a DEGRADE starting while waiting at the
  // commit height); an estimate 0.1 s old must not trigger it. S3 does not measure descent
  // inside COMMIT (plan line 793), so only this test pins it.
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t += kDt), 0.03, 0.0, 0.36);
  in.v_drone_N = Eigen::Vector3d(0.05, 0.0, 0.0);
  in.estimate_age_s = 0.1;
  f.step(in);
  EXPECT_EQ(f.state(), State::TRACK);
  in.t = (t += kDt);
  in.estimate_age_s = 0.03;  // fresh -> the same conditions do commit
  f.step(in);
  EXPECT_EQ(f.state(), State::COMMIT);
}

TEST(Fsm, NoCommitWhenRelativeVelocityHigh) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t + kDt), 0.03, 0.0, 0.36);
  in.v_drone_N = Eigen::Vector3d(0.0, 0.15, 0.0);
  f.step(in);
  EXPECT_EQ(f.state(), State::TRACK);
}

TEST(Fsm, MovingPadFeedForward) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::TRACK);
  FsmInputs in = withSixdof(base(t + kDt), 0.0, 0.0, 2.0);
  in.v_pad_N = Eigen::Vector3d(0, 2, 0);
  const Command c = f.step(in);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_NEAR(c.v_N.y(), 2.0, 1e-12);
  EXPECT_NEAR(c.v_N.x(), 0.0, 1e-12);
}

TEST(Fsm, HorizontalPiClampedAndIntegralResetOnStateChange) {
  FsmConfig cfg;
  LandingFsm f{cfg};
  double t = driveTo(f, State::TRACK);
  // Large error: P+I term saturates at vrel_max.
  Command c = f.step(withSixdof(base(t += kDt), 5.0, 0.0, 3.0));
  EXPECT_NEAR(c.v_N.head<2>().norm(), cfg.vrel_max_m_s, 1e-12);
  // Small error for 10 s: integral grows to its limit, kp*e + ki*i_limit.
  for (int i = 0; i < 500; ++i) c = f.step(withSixdof(base(t += kDt), 0.1, 0.0, 3.0));
  EXPECT_NEAR(c.v_N.x(), cfg.kp * 0.1 + cfg.ki * cfg.i_limit, 1e-9);
  // Leave TRACK and come back: integral starts from zero again.
  f.step(withBearing(base(t += kDt)));
  ASSERT_EQ(f.state(), State::HOMING);
  c = f.step(withSixdof(base(t += kDt), 0.1, 0.0, 3.0));
  ASSERT_EQ(f.state(), State::TRACK);
  EXPECT_NEAR(c.v_N.x(), cfg.kp * 0.1, 1e-9);
}

// ---------------------------------------------------------------- COMMIT / TOUCHDOWN

TEST(Fsm, CommitHasNoAbortOnSensorLoss) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::COMMIT);
  FsmInputs in = base(t + kDt);  // blind: no 6DOF, no bearing
  in.r_N = Eigen::Vector3d(0.02, -0.01, 0.2);
  const Command c = f.step(in);
  EXPECT_EQ(f.state(), State::COMMIT);
  ASSERT_EQ(c.kind, Command::Kind::Velocity);
  EXPECT_NEAR(c.v_N.z(), 0.35, 1e-12);
  EXPECT_NEAR(c.v_N.x(), 0.02, 1e-12);  // kp * e, no integral
}

// Blown off the pad in COMMIT (sima Task 12, S4). Losing the sensor there is expected and never
// aborts; a large horizontal error while still airborne does, if commit_abort_exy_m is set.
FsmConfig withCommitAbort() {
  FsmConfig c;
  c.commit_abort_exy_m = 0.10;
  c.commit_abort_min_h_m = 0.15;
  return c;
}

// COMMIT without any sensor data; only the dead-reckoned estimate is left.
FsmInputs blind(double t, double ex, double h) {
  FsmInputs in = withSixdof(base(t), ex, 0.0, h);
  in.sixdof_trusted = false;
  in.estimate_age_s = 0.5;
  return in;
}

TEST(Fsm, CommitClimbsWhenBlownOffThePad) {
  LandingFsm f{withCommitAbort()};
  const double t = driveTo(f, State::COMMIT);
  EXPECT_DOUBLE_EQ(f.step(blind(t + kDt, 0.09, 0.32)).v_N.z(), 0.35);
  EXPECT_EQ(f.state(), State::COMMIT);
  const Command c = f.step(blind(t + 2 * kDt, 0.11, 0.30));
  EXPECT_EQ(f.state(), State::RECOVER);
  EXPECT_DOUBLE_EQ(c.v_N.z(), -0.5);
}

TEST(Fsm, CommitAbortIsOffByDefault) {  // process.md §8: no abort below the commit height
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::COMMIT);
  f.step(blind(t + kDt, 1.0, 0.30));
  EXPECT_EQ(f.state(), State::COMMIT);
}

TEST(Fsm, CommitNeverAbortsNextToThePad) {
  // On the pad the blind estimate drifts, in height too. A climb then would be a take-off.
  LandingFsm f{withCommitAbort()};
  double t = driveTo(f, State::COMMIT);
  f.step(blind(t += kDt, 0.02, 0.14));
  f.step(blind(t += kDt, 0.50, 0.12));
  EXPECT_EQ(f.state(), State::COMMIT);
  f.step(blind(t += kDt, 0.50, 0.30));
  EXPECT_EQ(f.state(), State::COMMIT);
}

TEST(Fsm, CommitAbortWorksAgainInTheNextCommit) {
  LandingFsm f{withCommitAbort()};
  double t = driveTo(f, State::COMMIT);
  f.step(blind(t += kDt, 0.02, 0.14));  // low: no abort any more
  FsmInputs left = blind(t += kDt, 0.02, 0.14);
  left.offboard_active = false;
  f.step(left);
  ASSERT_EQ(f.state(), State::IDLE);
  f.step(base(t += kDt));
  f.step(withSixdof(base(t += kDt)));
  f.step(withSixdof(base(t += kDt), 0.01, 0.0, 0.36));
  ASSERT_EQ(f.state(), State::COMMIT);
  f.step(blind(t += kDt, 0.11, 0.30));
  EXPECT_EQ(f.state(), State::RECOVER);
}

TEST(Fsm, CommitDoesNotAbortWithoutAnEstimate) {
  LandingFsm f{withCommitAbort()};
  const double t = driveTo(f, State::COMMIT);
  FsmInputs in = blind(t + kDt, 1.0, 0.30);
  in.estimate_valid = false;
  f.step(in);
  EXPECT_EQ(f.state(), State::COMMIT);
}

TEST(Fsm, TouchdownDisarms) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::COMMIT);
  FsmInputs in = base(t + kDt);
  in.landed = true;
  EXPECT_EQ(f.step(in).kind, Command::Kind::Disarm);
  EXPECT_EQ(f.state(), State::TOUCHDOWN);
  in.t += kDt;
  EXPECT_EQ(f.step(in).kind, Command::Kind::Disarm);  // repeated until disarmed
  in.t += kDt;
  in.armed = false;
  EXPECT_EQ(f.step(in).kind, Command::Kind::HoldPosition);
  EXPECT_EQ(f.state(), State::IDLE);
}

// ---------------------------------------------------------------- RECOVER

TEST(Fsm, RecoverToTrackOnSixdof) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::RECOVER);
  f.step(withSixdof(base(t + kDt)));
  EXPECT_EQ(f.state(), State::TRACK);
}

TEST(Fsm, RecoverToHomingOnBearing) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::RECOVER);
  f.step(withBearing(base(t + kDt)));
  EXPECT_EQ(f.state(), State::HOMING);
}

TEST(Fsm, RecoverKeepsPadVelocityFeedForward) {
  LandingFsm f{FsmConfig{}};
  const double t = driveTo(f, State::RECOVER);
  FsmInputs in = base(t + kDt);
  in.v_pad_N = Eigen::Vector3d(1.0, 0.5, 0.0);
  const Command c = f.step(in);
  EXPECT_NEAR(c.v_N.x(), 1.0, 1e-12);
  EXPECT_NEAR(c.v_N.y(), 0.5, 1e-12);
  EXPECT_NEAR(c.v_N.z(), -0.5, 1e-12);
}

TEST(Fsm, RecoverTimeout) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::RECOVER);
  const double t0 = t;
  while (t < t0 + 2.98) {
    t += kDt;
    f.step(base(t));
    ASSERT_EQ(f.state(), State::RECOVER) << "t-t0=" << t - t0;
  }
  f.step(base(t0 + 3.1));
  EXPECT_EQ(f.state(), State::EXIT);
}

// ---------------------------------------------------------------- EXIT

TEST(Fsm, ExitEmitsHoldOnceThenIdleAndDoesNotReengage) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::RECOVER);
  f.step(base(t += 3.2));
  ASSERT_EQ(f.state(), State::EXIT);
  EXPECT_EQ(f.step(base(t += kDt)).kind, Command::Kind::SetModeHold);
  EXPECT_EQ(f.state(), State::IDLE);
  // PX4 takes a moment to leave Offboard; the FSM must not re-engage meanwhile.
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(f.step(base(t += kDt)).kind, Command::Kind::HoldPosition);
    EXPECT_EQ(f.state(), State::IDLE);
  }
  // Once Offboard has been left, a fresh engagement starts SEARCH again.
  FsmInputs off = base(t += kDt);
  off.offboard_active = false;
  f.step(off);
  f.step(base(t += kDt));
  EXPECT_EQ(f.state(), State::SEARCH);
}

TEST(Fsm, ExitSkipsModeCommandIfPilotAlreadyLeftOffboard) {
  LandingFsm f{FsmConfig{}};
  double t = driveTo(f, State::RECOVER);
  f.step(base(t += 3.2));
  ASSERT_EQ(f.state(), State::EXIT);
  FsmInputs in = base(t += kDt);
  in.offboard_active = false;
  EXPECT_EQ(f.step(in).kind, Command::Kind::HoldPosition);
  EXPECT_EQ(f.state(), State::IDLE);
}

TEST(Fsm, TimeInStateAndNames) {
  LandingFsm f{FsmConfig{}};
  f.step(base(1.0));
  EXPECT_NEAR(f.timeInState(1.5), 0.5, 1e-12);
  EXPECT_STREQ(landing_core::toString(State::TOUCHDOWN), "TOUCHDOWN");
  EXPECT_STREQ(landing_core::toString(State::IDLE), "IDLE");
}
