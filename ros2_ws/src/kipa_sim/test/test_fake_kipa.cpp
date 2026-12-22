// Tests for the ROS-free core of fake_kipa_node (plan Task 9): the odometry -> base_link
// adapter, the 380 Hz frame grid generated from ~250 Hz odometry, truth interpolation at
// t_f - latency, and the height-triggered fault schedule. Expected values are derived by
// hand in the comments, not with the code under test.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "kipa_sim/fake_kipa_core.hpp"

using kipa_sim::FakeKipa;
using kipa_sim::FakeKipaConfig;
using kipa_sim::FaultSchedule;
using kipa_sim::FrameClock;
using kipa_sim::PoseHistory;

namespace {

constexpr double kL = 1.0 / 380.0;  // the model's default latency (one frame)

Eigen::Isometry3d pose(double x, double y, double z, double yaw = 0.0, double roll = 0.0) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

double yawOf(const Eigen::Isometry3d& T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)); }

// Noise-free sensor: the pose output equals the truth exactly (variances aside).
FakeKipaConfig quietFake() {
  FakeKipaConfig c;
  c.T_W_pad = Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.04));
  c.sensor.jitter_pos_m = 0.0;
  c.sensor.att_bias_deg = 0.0;
  c.sensor.att_jitter_deg = 0.0;
  c.sensor.angle_noise_rad = 0.0;
  c.sensor.pos_bias_scale = 0.0;
  c.sensor.degrade_rate_per_s = 0.0;
  return c;
}

// Model-frame odometry for a level drone whose base_link is at (x, y, zb), nose east.
Eigen::Isometry3d odomForBaseLink(double x, double y, double zb) { return pose(x, y, zb - 0.24); }

}  // namespace

// ---------------------------------------------------------------- adapter

TEST(Adapter, BaseLinkOffsetIsInModelAxes) {
  // Task 8's measured spawn: model frame at (6, 4, -0.0157), yaw 0.7. Level: the 0.24 m
  // base_link offset points straight up -> z = -0.0157 + 0.24 = 0.2243; rotation unchanged.
  const Eigen::Isometry3d T = pose(6, 4, -0.0157, 0.7);
  const Eigen::Isometry3d B = kipa_sim::bodyFromModelOdom(T, Eigen::Vector3d(0, 0, 0.24));
  EXPECT_NEAR(B.translation().x(), 6.0, 1e-12);
  EXPECT_NEAR(B.translation().y(), 4.0, 1e-12);
  EXPECT_NEAR(B.translation().z(), 0.2243, 1e-12);
  EXPECT_TRUE(B.linear().isApprox(T.linear(), 1e-12));

  // Rolled +10 deg about x (yaw 0): R_x(10 deg) (0, 0, 0.24) = (0, -0.24 sin10, 0.24 cos10)
  // = (0, -0.04167556, 0.23635386) -> (6, 3.95832444, 0.22065386). Composing in world axes
  // instead would give (6, 4, 0.2243).
  const Eigen::Isometry3d R = pose(6, 4, -0.0157, 0.0, 10.0 * M_PI / 180.0);
  const Eigen::Isometry3d BR = kipa_sim::bodyFromModelOdom(R, Eigen::Vector3d(0, 0, 0.24));
  EXPECT_NEAR(BR.translation().x(), 6.0, 1e-8);
  EXPECT_NEAR(BR.translation().y(), 3.95832444, 1e-8);
  EXPECT_NEAR(BR.translation().z(), 0.22065386, 1e-8);
}

// ---------------------------------------------------------------- frame clock

TEST(FrameClock, FirstCallStartsTheGridAndEmitsNothing) {
  FrameClock c(380.0, 38);
  EXPECT_TRUE(c.advance(1.0).empty());
  // (1.0, 1.004]: 380 < n <= 381.52 -> n = 381
  auto f = c.advance(1.004);
  ASSERT_EQ(f.size(), 1u);
  EXPECT_NEAR(f[0], 381.0 / 380.0, 1e-12);
  // (1.004, 1.008]: 381.52 < n <= 383.04 -> n = 382, 383
  f = c.advance(1.008);
  ASSERT_EQ(f.size(), 2u);
  EXPECT_NEAR(f[0], 382.0 / 380.0, 1e-12);
  EXPECT_NEAR(f[1], 383.0 / 380.0, 1e-12);
  EXPECT_TRUE(c.advance(1.008).empty()) << "an equal stamp adds no frame";
}

TEST(FrameClock, OneSecondOf250HzOdometryGives380GridFrames) {
  FrameClock c(380.0, 38);
  c.advance(0.0);
  std::vector<double> all;
  for (int k = 1; k <= 250; ++k) {
    const auto f = c.advance(k / 250.0);
    all.insert(all.end(), f.begin(), f.end());
  }
  ASSERT_EQ(all.size(), 380u);  // n = 1 .. 380 in (0, 1]: none missing, none doubled
  for (std::size_t i = 0; i < all.size(); ++i) EXPECT_NEAR(all[i], (i + 1) / 380.0, 1e-12) << i;
}

TEST(FrameClock, TimeGoingBackwardsRestartsTheGrid) {
  FrameClock c(380.0, 38);
  c.advance(5.0);
  EXPECT_EQ(c.advance(5.004).size(), 1u);
  EXPECT_TRUE(c.advance(1.0).empty()) << "world reset: nothing for the backwards step";
  const auto f = c.advance(1.004);
  ASSERT_EQ(f.size(), 1u);
  EXPECT_NEAR(f[0], 381.0 / 380.0, 1e-12);
}

TEST(FrameClock, LongGapEmitsOnlyTheNewestFrames) {
  FrameClock c(380.0, 38);
  c.advance(0.0);
  // (0, 10] holds frames 1..3800; only the newest 38 (3763..3800) come out.
  auto f = c.advance(10.0);
  ASSERT_EQ(f.size(), 38u);
  EXPECT_NEAR(f.front(), 3763.0 / 380.0, 1e-12);
  EXPECT_NEAR(f.back(), 10.0, 1e-12);
  f = c.advance(10.004);  // continues at frame 3801
  ASSERT_EQ(f.size(), 1u);
  EXPECT_NEAR(f[0], 3801.0 / 380.0, 1e-12);
}

// ---------------------------------------------------------------- pose history

TEST(PoseHistory, InterpolatesInTheRightIntervalAndClamps) {
  PoseHistory h(8);
  EXPECT_FALSE(h.at(0.0).has_value());
  h.push(0.000, pose(0.0, 0, 0, 0.0));
  h.push(0.004, pose(0.4, 0, 0, 0.4));
  h.push(0.008, pose(0.4, 0, 0, 0.8));
  // t = 0.002 is in the FIRST interval: x 0.2, yaw 0.2. (Extrapolating from the newest
  // pair would give x 0.4, yaw 0.2.)
  auto p = h.at(0.002);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->translation().x(), 0.2, 1e-12);
  EXPECT_NEAR(yawOf(*p), 0.2, 1e-12);
  p = h.at(0.006);  // second interval: x 0.4, yaw 0.6
  EXPECT_NEAR(p->translation().x(), 0.4, 1e-12);
  EXPECT_NEAR(yawOf(*p), 0.6, 1e-12);
  p = h.at(-1.0);  // clamped to the oldest
  EXPECT_NEAR(p->translation().x(), 0.0, 1e-12);
  EXPECT_NEAR(yawOf(*p), 0.0, 1e-12);
  p = h.at(1.0);  // clamped to the newest
  EXPECT_NEAR(p->translation().x(), 0.4, 1e-12);
  EXPECT_NEAR(yawOf(*p), 0.8, 1e-12);
}

TEST(PoseHistory, KeepsCapacityIgnoresOlderStampsReplacesEqual) {
  PoseHistory h(3);
  for (int t = 0; t <= 3; ++t) h.push(t, pose(t, 0, 0));  // keeps t = 1, 2, 3
  EXPECT_NEAR(h.at(0.5)->translation().x(), 1.0, 1e-12) << "t = 0 was evicted";
  h.push(2.5, pose(99, 0, 0));  // older than the newest: ignored
  EXPECT_NEAR(h.at(3.0)->translation().x(), 3.0, 1e-12);
  EXPECT_NEAR(h.at(2.5)->translation().x(), 2.5, 1e-12);
  h.push(3.0, pose(7, 0, 0));  // equal stamp: replaces the newest
  EXPECT_NEAR(h.at(3.0)->translation().x(), 7.0, 1e-12);
}

// ---------------------------------------------------------------- fault schedule

TEST(FaultSchedule, RejectsMalformedLists) {
  EXPECT_THROW(FaultSchedule({1.0, 2.0}), std::invalid_argument);            // not triples
  EXPECT_THROW(FaultSchedule({1.0, 3.0, 0.5}), std::invalid_argument);       // unknown kind
  EXPECT_THROW(FaultSchedule({1.0, 2.0, 0.0}), std::invalid_argument);       // DROPOUT needs duration
  EXPECT_THROW(FaultSchedule({0.0, 1.0, 0.0}), std::invalid_argument);       // trigger must be > 0
  EXPECT_NO_THROW(FaultSchedule({3.0, 1.0, 0.0, 1.0, 2.0, 0.5}));
  EXPECT_EQ(FaultSchedule({3.0, 1.0, 0.0, 1.0, 2.0, 0.5}).size(), 2u);
}

TEST(FaultSchedule, FiresOnceOnTheWayDownNotAtTakeoff) {
  FaultSchedule s({1.0, 2.0, 0.5});
  EXPECT_TRUE(s.update(0.3).empty()) << "starts below the trigger: not armed";
  EXPECT_TRUE(s.update(0.9).empty());
  EXPECT_TRUE(s.update(1.5).empty()) << "now armed";
  const auto f = s.update(0.95);
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].kind, 2);
  EXPECT_DOUBLE_EQ(f[0].duration_s, 0.5);
  EXPECT_TRUE(s.update(1.5).empty());
  EXPECT_TRUE(s.update(0.5).empty()) << "fires only once";
}

// ---------------------------------------------------------------- FakeKipa

TEST(FakeKipa, FramesShowTheTruthOneLatencyBeforeTheirStamp) {
  // Level drone, nose east, base_link 1.2 m up, flying north at 1 m/s from y = -0.5 over a
  // pad at (0, 0, 0.04). Sensor = base_link - 0.127 m -> 1.073 m, i.e. 1.033 m above the pad
  // top. In M (x = pad +X = east, y = into the pad, z = pad +Y = north):
  //   p_MS(t_f) = (0, -1.033, y(t_f - L)) with y(t) = -0.5 + t.
  FakeKipa fk{quietFake()};
  std::vector<kipa_sim::Frame> frames;
  for (int k = 0; k <= 250; ++k) {
    const double t = k / 250.0;
    auto out = fk.onDroneOdom(t, odomForBaseLink(0.0, -0.5 + t, 1.2));
    frames.insert(frames.end(), out.frames.begin(), out.frames.end());
  }
  ASSERT_EQ(frames.size(), 380u);
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const auto& f = frames[i];
    EXPECT_NEAR(f.t, (i + 1) / 380.0, 1e-12) << "stamp on the 1/380 grid";
    EXPECT_EQ(f.seq, i + 1);
    ASSERT_TRUE(f.pose.has_value()) << i;
    EXPECT_NEAR(f.pose->p.x(), 0.0, 1e-9) << i;
    EXPECT_NEAR(f.pose->p.y(), -1.033, 1e-9) << i;
    EXPECT_NEAR(f.pose->p.z(), -0.5 + (f.t - kL), 1e-9) << i;
  }
}

TEST(FakeKipa, ScheduledDropoutFiresOnceOnDescentAndSilencesThePose) {
  // Over the pad centre; sensor height h_s = base_link - 0.167. Climb from h_s 0.3 to 2.0 m
  // in 2 s, then descend to 0.5 m in 2 s. DROPOUT 0.5 s scheduled at 1.0 m.
  FakeKipaConfig c = quietFake();
  c.fault_schedule = {1.0, 2.0, 0.5};
  FakeKipa fk{c};
  std::vector<kipa_sim::FaultEvent> events;
  std::vector<kipa_sim::Frame> frames;
  for (int k = 0; k <= 1000; ++k) {
    const double t = k / 250.0;
    const double hs = t <= 2.0 ? 0.3 + 0.85 * t : 2.0 - 0.75 * (t - 2.0);
    auto out = fk.onDroneOdom(t, odomForBaseLink(0.0, 0.0, hs + 0.167));
    events.insert(events.end(), out.faults.begin(), out.faults.end());
    frames.insert(frames.end(), out.frames.begin(), out.frames.end());
  }
  ASSERT_EQ(events.size(), 1u);
  const auto& e = events[0];
  EXPECT_TRUE(e.accepted);
  EXPECT_EQ(e.fault.kind, 2);
  EXPECT_LT(e.h_sensor_m, 1.0);
  EXPECT_GT(e.h_sensor_m, 0.99);  // descending 0.75 m/s: < 2 mm per frame
  EXPECT_GT(e.t, 2.0) << "on the way down";
  int silent_with_pose = 0, after_with_pose = 0;
  for (const auto& f : frames) {
    if (f.t >= e.t && f.t < e.t + 0.49 && f.pose) ++silent_with_pose;
    if (f.t > e.t + 0.55 && f.t < e.t + 0.6 && f.pose) ++after_with_pose;
  }
  EXPECT_EQ(silent_with_pose, 0) << "no pose during the dropout";
  EXPECT_GT(after_with_pose, 0) << "pose back after relock";
}

TEST(FakeKipa, ScheduledDegradeWithout6dofIsReportedRefused) {
  // Pad 10 m east: no 6DOF. A DEGRADE at 1.0 m fires but SensorModel refuses it.
  FakeKipaConfig c = quietFake();
  c.T_W_pad = Eigen::Isometry3d(Eigen::Translation3d(10, 0, 0.04));
  c.fault_schedule = {1.0, 1.0, 0.0};
  FakeKipa fk{c};
  std::vector<kipa_sim::FaultEvent> events;
  for (int k = 0; k <= 750; ++k) {
    const double t = k / 250.0;
    const double hs = t <= 1.5 ? 0.3 + t : 1.8 - (t - 1.5);
    auto out = fk.onDroneOdom(t, odomForBaseLink(0.0, 0.0, hs + 0.167));
    events.insert(events.end(), out.faults.begin(), out.faults.end());
  }
  ASSERT_EQ(events.size(), 1u);
  EXPECT_FALSE(events[0].accepted);
}

TEST(FakeKipa, MovingPadUsesInterpolatedPadOdometry) {
  // Pad moving east at 1 m/s (pad link at (t - 0.5, 0, 0.04)), drone hovering at
  // base_link (0, 0, 1.2). p_MS.x = drone x - pad x = -(t_f - L - 0.5). No frames before the
  // first pad pose.
  FakeKipaConfig c = quietFake();
  c.pad_moving = true;
  FakeKipa fk{c};
  EXPECT_TRUE(fk.onDroneOdom(0.0, odomForBaseLink(0, 0, 1.2)).frames.empty());
  EXPECT_TRUE(fk.onDroneOdom(0.004, odomForBaseLink(0, 0, 1.2)).frames.empty()) << "no pad pose yet";
  std::vector<kipa_sim::Frame> frames;
  for (int k = 2; k <= 250; ++k) {
    const double t = k / 250.0;
    fk.onPadOdom(t, pose(t - 0.5, 0, 0.04));
    auto out = fk.onDroneOdom(t, odomForBaseLink(0, 0, 1.2));
    frames.insert(frames.end(), out.frames.begin(), out.frames.end());
  }
  ASSERT_GT(frames.size(), 370u);
  int checked = 0;
  for (const auto& f : frames) {
    if (f.t - kL < 0.008) continue;  // truth before the second pad pose is clamped
    ASSERT_TRUE(f.pose.has_value());
    EXPECT_NEAR(f.pose->p.x(), -(f.t - kL - 0.5), 1e-9);
    EXPECT_NEAR(f.pose->p.y(), -1.033, 1e-9);
    ++checked;
  }
  EXPECT_GT(checked, 360);
}

TEST(FakeKipa, LatencyMayExceedAFewOdometrySamples) {
  // 50 ms latency (a sweep value for the moving pad) at 250 Hz odometry is 12.5 samples back.
  // Drone flying north at 1 m/s from y = -0.5: p_MS.z = -0.5 + (t_f - 0.05).
  FakeKipaConfig c = quietFake();
  c.sensor.latency_s = 0.05;
  FakeKipa fk{c};
  int checked = 0;
  for (int k = 0; k <= 250; ++k) {
    const double t = k / 250.0;
    for (const auto& f : fk.onDroneOdom(t, odomForBaseLink(0.0, -0.5 + t, 1.2)).frames) {
      if (f.t < 0.06) continue;  // truth before the first odometry sample is clamped
      ASSERT_TRUE(f.pose.has_value());
      EXPECT_NEAR(f.pose->p.z(), -0.5 + (f.t - 0.05), 1e-9) << "t_f = " << f.t;
      ++checked;
    }
  }
  EXPECT_GT(checked, 350);
}

TEST(FakeKipa, WorldResetRestartsTheSensorAndTheFaultSchedule) {
  // Session 1 descends 2.0 -> 0.5 m (the scheduled dropout at 1.0 m fires) and is then in a
  // 60 s dropout when the world restarts. Session 2 must start with a working sensor (pose on
  // the first frame, seq from 1) and fire the scheduled fault again.
  FakeKipaConfig c = quietFake();
  c.fault_schedule = {1.0, 2.0, 0.1};
  FakeKipa fk{c};
  std::vector<kipa_sim::Frame> frames;
  auto descend = [&](void) {
    std::size_t fired = 0;
    frames.clear();
    for (int k = 0; k <= 250; ++k) {
      auto out = fk.onDroneOdom(k / 250.0, odomForBaseLink(0, 0, 2.0 - 1.5 * k / 250.0 + 0.167));
      fired += out.faults.size();
      frames.insert(frames.end(), out.frames.begin(), out.frames.end());
    }
    return fired;
  };
  ASSERT_EQ(descend(), 1u);
  ASSERT_TRUE(fk.injectFault(2, 60.0, 0.0));
  ASSERT_FALSE(fk.onDroneOdom(1.02, odomForBaseLink(0, 0, 0.667)).frames.back().pose.has_value());
  EXPECT_EQ(descend(), 1u) << "the schedule starts over";
  EXPECT_EQ(frames.front().seq, 1u);
  EXPECT_TRUE(frames.front().pose.has_value()) << "not stuck in the old session's dropout";
}
