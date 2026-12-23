// ApproachManager tests (GPS approach design, docs/superpowers/specs/2026-12-23-gps-approach-design.md).
// The simulated drone flies in a straight line at constant speed; geometry is worked out in the comments.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "landing_core/approach.hpp"

using namespace landing_core;
using Eigen::Vector3d;
using Kind = ApproachCommand::Kind;

namespace {

constexpr double kLat = 15.42734419, kLon = 73.9815321;  // GEC Goa: PX4's local origin here

ApproachConfig cfg() {
  ApproachConfig c;  // the pad is 60.0 m north and 20.0 m east of the origin
  c.pad_lat_deg = 15.42788378;
  c.pad_lon_deg = 73.98171869;
  return c;
}

// Hovering in Hold above the origin, 9.9 m above the pad top (which is at local z = 0.1).
ApproachInputs hover(double t = 0.0) {
  ApproachInputs in;
  in.t = t;
  in.armed = in.hold_active = in.position_ok = true;
  in.eph_m = 0.8;
  in.ref_lat_deg = kLat;
  in.ref_lon_deg = kLon;
  in.ref_alt_m = 121.0;
  in.p_N = Vector3d(0, 0, -9.8);
  in.pad_z_N = 0.1;
  return in;
}

struct Sent {
  double t;
  ApproachCommand c;
};

// Steps at 50 Hz until `until`. After a FlyTo the drone flies there at `speed` (0: it ignores
// the command). `change` may alter the inputs of every step.
struct Flight {
  explicit Flight(ApproachConfig c) : m(c) { EXPECT_EQ(m.start(in), ""); }
  void run(double until, double speed = 3.0, std::function<void(ApproachInputs&)> change = {}) {
    const Vector3d target(60.0, 20.0, -9.9);
    for (; in.t < until - 1e-9; in.t += 0.02) {
      const Vector3d r = target - in.p_N;
      in.v_N = flying && r.norm() > 0.05 ? Vector3d(r.normalized() * speed) : Vector3d::Zero();
      in.p_N += in.v_N * 0.02;
      ApproachInputs now = in;
      if (flying && reports) {  // PX4 has accepted our target, and says so
        const ApproachCommand& c = sent.back().c;
        now.px4_target = GlobalPoint{c.lat_deg, c.lon_deg, static_cast<float>(c.alt_amsl_m)};
      }
      if (change) change(now);
      if (const auto c = m.step(now)) {
        sent.push_back({in.t, *c});
        flying = c->kind == Kind::FlyTo;
      }
    }
  }
  int count(Kind k) const {
    int n = 0;
    for (const auto& s : sent) n += s.c.kind == k;
    return n;
  }
  ApproachInputs in = hover();
  ApproachManager m;
  bool flying = false, reports = true;
  std::vector<Sent> sent;
};

}  // namespace

TEST(Approach, LatLonToNorthEast) {
  // 1e-5 deg: 1.11195 m of latitude; times cos(15.427 deg) = 0.96397 for longitude.
  const auto n = latLonToNorthEast(kLat + 1e-5, kLon, kLat, kLon);
  EXPECT_NEAR(n.x(), 1.11195, 1e-4);
  EXPECT_NEAR(n.y(), 0.0, 1e-9);
  const auto w = latLonToNorthEast(kLat, kLon - 1e-5, kLat, kLon);
  EXPECT_NEAR(w.x(), 0.0, 1e-9);
  EXPECT_NEAR(w.y(), -1.07188, 1e-4);
}

TEST(Approach, EveryStartCheckRefusesWithItsOwnReason) {
  auto refused = [](std::function<void(ApproachInputs&, ApproachConfig&)> spoil) {
    ApproachInputs in = hover();
    ApproachConfig c = cfg();
    spoil(in, c);
    ApproachManager m(c);
    const std::string why = m.start(in);
    EXPECT_EQ(m.state(), why.empty() ? ApproachState::FLY_TO_PAD : ApproachState::OFF);
    return why;
  };
  auto has = [](const std::string& why, const char* word) { return why.find(word) != std::string::npos; };
  EXPECT_EQ(refused([](auto&, auto&) {}), "");
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.armed = false; }), "not armed"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.landed = true; }), "on the ground"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.hold_active = false; }), "not in Hold"));
  EXPECT_TRUE(has(refused([](auto&, auto& c) { c.pad_lat_deg = c.pad_lon_deg = 0.0; }), "not set"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.position_ok = false; }), "GPS"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.eph_m = 3.1; }), "GPS"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.eph_m = NAN; }), "GPS"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.pad_z_N.reset(); }), "altitude is unknown"));
  EXPECT_TRUE(has(refused([](auto&, auto& c) { std::swap(c.pad_lat_deg, c.pad_lon_deg); }), "m away"));
  EXPECT_TRUE(has(refused([](auto& in, auto&) { in.p_N.z() = -4.8; }), "above the pad"));
}

TEST(Approach, FliesToThePadAndHandsOver) {
  Flight f(cfg());
  f.run(22.4);  // 63.2 m at 3 m/s = 21.1 s, plus 1 s of standing still
  ASSERT_EQ(f.m.state(), ApproachState::HANDOVER);
  ASSERT_EQ(f.count(Kind::FlyTo), 1) << "sent once, not on a timer";
  const ApproachCommand c = f.sent.front().c;
  EXPECT_DOUBLE_EQ(c.lat_deg, 15.42788378);
  EXPECT_DOUBLE_EQ(c.lon_deg, 73.98171869);
  EXPECT_NEAR(c.alt_amsl_m, 130.9, 1e-9);  // 121 - 0.1 + 10
  EXPECT_DOUBLE_EQ(c.speed_m_s, 3.0);
  EXPECT_EQ(f.count(Kind::RequestOffboard), 1);
  f.run(24.0, 3.0, [](ApproachInputs& in) { in.hold_active = false; in.offboard_active = true; });
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("handed over"), std::string::npos);
  EXPECT_EQ(f.count(Kind::Stop), 0);
}

TEST(Approach, AltitudeFollowsAPadBelowOrAboveTheTakeOffPoint) {
  for (const double pad_z : {2.2, -1.5}) {
    ApproachInputs in = hover();
    in.pad_z_N = pad_z;
    ApproachManager m(cfg());
    ASSERT_EQ(m.start(in), "");
    EXPECT_NEAR(m.step(in)->alt_amsl_m, 121.0 - pad_z + 10.0, 1e-9);
  }
}

TEST(Approach, ArrivalNeedsTheFullHoldTimeWithoutABreak) {
  Flight f(cfg());
  f.run(60.0, 3.0, [](ApproachInputs& in) {  // a gust every 0.9 s
    if (in.t > 20.0 && std::fmod(in.t, 0.9) < 0.02) in.v_N.x() = 0.8;
  });
  EXPECT_EQ(f.m.state(), ApproachState::FLY_TO_PAD);
  EXPECT_EQ(f.sent.size(), 1u) << "waiting at the pad is not a lack of progress";
  f.run(61.5);
  EXPECT_EQ(f.m.state(), ApproachState::HANDOVER);
}

TEST(Approach, WithoutAutoOffboardItStaysInHold) {
  ApproachConfig c = cfg();
  c.approach_auto_offboard = false;
  Flight f(c);
  f.run(40.0);
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("arrived"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u);
}

TEST(Approach, NothingIsSentOncePx4HasLeftHold) {
  for (const double t_takeover : {0.0, 0.1, 10.0, 22.5}) {  // before the first command, on the way, in HANDOVER
    Flight f(cfg());
    f.run(t_takeover);
    const auto before = f.sent.size();
    f.run(t_takeover + 100.0, 3.0, [](ApproachInputs& in) { in.hold_active = false; });
    EXPECT_EQ(f.m.state(), ApproachState::OFF);
    EXPECT_EQ(f.sent.size(), before) << "takeover at " << t_takeover;
    f.run(t_takeover + 110.0);  // back in Hold: only a new start command may start it again
    EXPECT_EQ(f.sent.size(), before);
  }
}

TEST(Approach, AnIgnoredTargetIsSentOnceMoreAndThenGivenUp) {
  Flight f(cfg());
  f.run(30.0, 0.0);
  ASSERT_EQ(f.sent.size(), 3u);
  EXPECT_EQ(f.sent[1].c.kind, Kind::FlyTo);
  EXPECT_NEAR(f.sent[1].t, 5.0, 0.05);
  EXPECT_EQ(f.sent[2].c.kind, Kind::Stop);
  EXPECT_NEAR(f.sent[2].t, 10.0, 0.05);
  EXPECT_NE(f.m.reason().find("geofence"), std::string::npos);
}

TEST(Approach, AStopOnTheWayIsNotOverridden) {
  // The operator pressed Pause in QGC: PX4 stays in Hold, the drone stands still.
  Flight f(cfg());
  f.run(10.0);
  f.flying = false;
  f.run(60.0);
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("stopped on the way"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u) << "neither a new target nor a Stop";
}

TEST(Approach, BadGpsStopsTheDrone) {
  for (const bool lost : {true, false}) {
    Flight f(cfg());
    f.run(10.0);
    f.run(12.0, 3.0, [lost](ApproachInputs& in) { lost ? void(in.position_ok = false) : void(in.eph_m = 3.5); });
    ASSERT_EQ(f.sent.size(), 2u);
    EXPECT_EQ(f.sent[1].c.kind, Kind::Stop);
    EXPECT_NE(f.m.reason().find("GPS"), std::string::npos);
  }
}

TEST(Approach, TimeoutStopsTheDrone) {
  Flight f(cfg());
  f.run(100.0, 0.4);  // 63 m at 0.4 m/s would take 158 s
  ASSERT_EQ(f.sent.size(), 2u);
  EXPECT_EQ(f.sent[1].c.kind, Kind::Stop);
  EXPECT_NEAR(f.sent[1].t, 90.0, 0.05);
}

TEST(Approach, OffboardIsRequestedEveryHalfSecondThenGivenUp) {
  Flight f(cfg());
  f.run(40.0);  // PX4 never leaves Hold
  EXPECT_NEAR(f.count(Kind::RequestOffboard), 10, 1);  // 5 s, every 0.5 s
  EXPECT_EQ(f.count(Kind::Stop), 0) << "it already hovers above the pad";
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("did not accept"), std::string::npos);
}

TEST(Approach, StartingTwiceChangesNothing) {
  Flight f(cfg());
  f.run(10.0);
  EXPECT_NE(f.m.start(f.in).find("already running"), std::string::npos);
  f.run(22.4);
  EXPECT_EQ(f.m.state(), ApproachState::HANDOVER);
  EXPECT_EQ(f.count(Kind::FlyTo), 1);
}

TEST(Approach, StartingAboveThePadHandsOverAtOnce) {
  Flight f(cfg());
  f.in.p_N = Vector3d(60.3, 19.8, -9.5);
  f.run(2.0, 0.0);
  EXPECT_EQ(f.m.state(), ApproachState::HANDOVER);
  EXPECT_EQ(f.count(Kind::Stop), 0);
}

TEST(Approach, ANewStartAfterAFailureStartsClean) {
  Flight f(cfg());
  f.run(10.0);
  f.flying = false;  // paused on the way
  f.run(20.0);
  ASSERT_EQ(f.m.state(), ApproachState::OFF);
  f.sent.clear();
  ASSERT_EQ(f.m.start(f.in), "");
  EXPECT_EQ(f.m.reason(), "");
  f.run(32.0, 0.0);  // now PX4 ignores the target: sent, sent once more, given up
  ASSERT_EQ(f.sent.size(), 3u);
  EXPECT_EQ(f.sent[1].c.kind, Kind::FlyTo);
  EXPECT_EQ(f.sent[2].c.kind, Kind::Stop);
}

TEST(Approach, DisarmingEndsItSilently) {
  // Disarmed on the ground, PX4 can still say Hold. A target sent now would wait for the next flight.
  Flight f(cfg());
  f.run(2.0, 0.0);
  f.run(20.0, 0.0, [](ApproachInputs& in) { in.armed = false; });
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("disarmed"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u);
}

TEST(Approach, APauseRightAfterTheStartIsNotOverridden) {
  // Paused after 0.6 m, less than progress_min_m. Only the speed shows that the drone was on its way.
  Flight f(cfg());
  f.run(0.2);
  f.flying = false;
  f.run(60.0);
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("stopped on the way"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u) << "neither a new target nor a Stop";
}

TEST(Approach, AGoToAfterAnIgnoredTargetIsNotOverridden) {
  // The target had no effect, so the operator sends the drone elsewhere: 2 m/s south, away from the pad.
  Flight f(cfg());
  f.run(3.0, 0.0);
  f.run(60.0, 0.0, [](ApproachInputs& in) {
    in.v_N = Vector3d(-2.0, 0, 0);
    in.p_N.x() -= 2.0 * (in.t - 3.0);
  });
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_EQ(f.sent.size(), 1u);
}

namespace {
const GlobalPoint kHoldPoint{kLat, kLon, 130.8f}, kElsewhere{kLat + 1e-4, kLon, 130.8f};

GlobalPoint padPoint(const Flight& f) {
  const ApproachCommand& c = f.sent.front().c;
  return {c.lat_deg, c.lon_deg, static_cast<float>(c.alt_amsl_m)};
}
}  // namespace

TEST(Approach, ANewTargetFromSomebodyElseEndsItAtOnce) {
  // Pause and "Go to location" in QGC leave PX4 in Hold, but change the point it reports flying to.
  // 0.06: before PX4 has reported ours. 20.9: 0.5 m from the pad, where standing still looks like arriving.
  // 22.4: in HANDOVER.
  for (const double t_other : {0.06, 0.5, 10.0, 20.9, 22.4}) {
    Flight f(cfg());
    f.run(t_other, 3.0, [&f](ApproachInputs& in) { in.px4_target = in.t < 0.1 ? kHoldPoint : padPoint(f); });
    const auto before = f.sent.size();
    ASSERT_NE(f.m.state(), ApproachState::OFF) << "at " << t_other;
    f.flying = false;
    f.run(t_other + 0.02, 0.0, [](ApproachInputs& in) { in.px4_target = kElsewhere; });
    EXPECT_EQ(f.m.state(), ApproachState::OFF) << "at " << t_other;
    EXPECT_NE(f.m.reason().find("another target"), std::string::npos);
    f.run(t_other + 100.0, 0.0, [](ApproachInputs& in) { in.px4_target = kElsewhere; });
    EXPECT_EQ(f.sent.size(), before) << "at " << t_other;
  }
}

TEST(Approach, WithoutPx4sConfirmationItStaysInHold) {
  // No report of PX4's target ever arrives, e.g. because the firmware does not publish it. Then a Pause just
  // before the pad would go unnoticed, so the node must not go on to the landing by itself.
  Flight f(cfg());
  f.reports = false;
  f.run(60.0);
  EXPECT_EQ(f.m.state(), ApproachState::OFF);
  EXPECT_NE(f.m.reason().find("did not confirm"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u) << "no Offboard, no Stop";
}

TEST(Approach, GoingBackToTheHoldPointOfBeforeIsSomebodyElsesTargetToo) {
  Flight f(cfg());
  f.run(10.0, 3.0, [&f](ApproachInputs& in) { in.px4_target = in.t < 0.1 ? kHoldPoint : padPoint(f); });
  f.run(10.1, 3.0, [](ApproachInputs& in) { in.px4_target = kHoldPoint; });
  EXPECT_NE(f.m.reason().find("another target"), std::string::npos);
  EXPECT_EQ(f.sent.size(), 1u);
}

TEST(Approach, AnUnchangedTargetMeansPx4IgnoredOurs) {
  // Refused by the geofence: PX4 keeps reporting the old point. That is not somebody else's.
  Flight f(cfg());
  f.run(30.0, 0.0, [](ApproachInputs& in) { in.px4_target = kHoldPoint; });
  ASSERT_EQ(f.sent.size(), 3u);
  EXPECT_EQ(f.sent[1].c.kind, Kind::FlyTo);
  EXPECT_EQ(f.sent[2].c.kind, Kind::Stop);
  EXPECT_NE(f.m.reason().find("geofence"), std::string::npos);
}
