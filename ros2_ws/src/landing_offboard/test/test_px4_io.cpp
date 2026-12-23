// px4_io tests (plan Task 10 Step 1): Px4Io.TimestampsZero, VelocityModeFlags, HoldModeFlags,
// SetModeHoldParams, plus DisarmParams.
#include <gtest/gtest.h>

#include <cmath>

#include "px4_io.hpp"

using landing_core::Command;
using namespace landing_offboard;

namespace {

void expectOnlyFlag(const px4_msgs::msg::OffboardControlMode& m, bool position, bool velocity) {
  EXPECT_EQ(m.position, position);
  EXPECT_EQ(m.velocity, velocity);
  EXPECT_FALSE(m.acceleration);
  EXPECT_FALSE(m.attitude);
  EXPECT_FALSE(m.body_rate);
  EXPECT_FALSE(m.thrust_and_torque);
  EXPECT_FALSE(m.direct_actuator);
}

template <class A>
bool allNan(const A& a) {
  for (float v : a)
    if (!std::isnan(v)) return false;
  return true;
}

void expectCommandIds(const px4_msgs::msg::VehicleCommand& c) {
  EXPECT_EQ(c.target_system, 1);
  EXPECT_EQ(c.target_component, 1);
  EXPECT_EQ(c.source_system, 1);
  EXPECT_EQ(c.source_component, 1);
  EXPECT_TRUE(c.from_external);
}

}  // namespace

TEST(Px4Io, TimestampsZero) {
  EXPECT_EQ(makeOffboardMode(Command::Kind::Velocity).timestamp, 0u);
  EXPECT_EQ(makeOffboardMode(Command::Kind::HoldPosition).timestamp, 0u);
  EXPECT_EQ(makeHoldSetpoint(Eigen::Vector3d(1, 2, -3), 0.5f).timestamp, 0u);
  EXPECT_EQ(makeVelocitySetpoint(Eigen::Vector3d(0.1, 0.2, 0.3), 0.5f).timestamp, 0u);
  EXPECT_EQ(makeSetModeHold().timestamp, 0u);
  EXPECT_EQ(makeDisarm().timestamp, 0u);
}

TEST(Px4Io, VelocityModeFlags) {
  expectOnlyFlag(makeOffboardMode(Command::Kind::Velocity), false, true);
  const auto sp = makeVelocitySetpoint(Eigen::Vector3d(0.1, -0.2, 0.35), 1.25f);
  EXPECT_TRUE(allNan(sp.position));
  EXPECT_FLOAT_EQ(sp.velocity[0], 0.1f);
  EXPECT_FLOAT_EQ(sp.velocity[1], -0.2f);
  EXPECT_FLOAT_EQ(sp.velocity[2], 0.35f);  // NED: +z = down
  EXPECT_TRUE(allNan(sp.acceleration));
  EXPECT_TRUE(allNan(sp.jerk));
  EXPECT_FLOAT_EQ(sp.yaw, 1.25f);
  EXPECT_TRUE(std::isnan(sp.yawspeed));
}

TEST(Px4Io, HoldModeFlags) {
  // Position control for a hold, and for every kind that is not a velocity.
  expectOnlyFlag(makeOffboardMode(Command::Kind::HoldPosition), true, false);
  expectOnlyFlag(makeOffboardMode(Command::Kind::SetModeHold), true, false);
  expectOnlyFlag(makeOffboardMode(Command::Kind::Disarm), true, false);
  const auto sp = makeHoldSetpoint(Eigen::Vector3d(1.0, 2.0, -3.0), -0.75f);
  EXPECT_FLOAT_EQ(sp.position[0], 1.0f);
  EXPECT_FLOAT_EQ(sp.position[1], 2.0f);
  EXPECT_FLOAT_EQ(sp.position[2], -3.0f);
  EXPECT_TRUE(allNan(sp.velocity));
  EXPECT_TRUE(allNan(sp.acceleration));
  EXPECT_TRUE(allNan(sp.jerk));
  EXPECT_FLOAT_EQ(sp.yaw, -0.75f);
  EXPECT_TRUE(std::isnan(sp.yawspeed));
}

TEST(Px4Io, SetModeHoldParams) {
  const auto c = makeSetModeHold();
  EXPECT_EQ(c.command, 176u);
  EXPECT_FLOAT_EQ(c.param1, 1.0f);  // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
  EXPECT_FLOAT_EQ(c.param2, 4.0f);  // PX4_CUSTOM_MAIN_MODE_AUTO
  EXPECT_FLOAT_EQ(c.param3, 3.0f);  // PX4_CUSTOM_SUB_MODE_AUTO_LOITER
  expectCommandIds(c);
}

TEST(Px4Io, DisarmParams) {
  const auto c = makeDisarm();
  EXPECT_EQ(c.command, 400u);
  EXPECT_FLOAT_EQ(c.param1, 0.0f);  // disarm
  EXPECT_FLOAT_EQ(c.param2, 0.0f);  // not forced (21196 would force-disarm in flight)
  expectCommandIds(c);
}

TEST(Px4Io, FlyToParams) {
  const auto c = makeFlyTo(15.42788378, 73.98171869, 130.9, 3.0);
  EXPECT_EQ(c.command, 192u);
  EXPECT_FLOAT_EQ(c.param1, 3.0f);
  EXPECT_FLOAT_EQ(c.param2, 1.0f);  // without it PX4 answers "unsupported"
  EXPECT_TRUE(std::isnan(c.param3) && std::isnan(c.param4));
  EXPECT_DOUBLE_EQ(c.param5, 15.42788378);  // double: a float could be 0.4 m off
  EXPECT_DOUBLE_EQ(c.param6, 73.98171869);
  EXPECT_FLOAT_EQ(c.param7, 130.9f);
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}

TEST(Px4Io, StopParams) {
  const auto c = makeStop();
  EXPECT_EQ(c.command, 192u);
  EXPECT_FLOAT_EQ(c.param2, 1.0f);
  for (const double p : {double(c.param1), double(c.param3), double(c.param4), c.param5, c.param6, double(c.param7)})
    EXPECT_TRUE(std::isnan(p));  // all NaN = "pause here"; a 0 would be a place in the Gulf of Guinea
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}

TEST(Px4Io, RequestOffboardParams) {
  const auto c = makeRequestOffboard();
  EXPECT_EQ(c.command, 176u);
  EXPECT_FLOAT_EQ(c.param1, 1.0f);
  EXPECT_FLOAT_EQ(c.param2, 6.0f);
  EXPECT_EQ(c.timestamp, 0u);
  expectCommandIds(c);
}
