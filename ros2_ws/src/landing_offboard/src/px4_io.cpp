// px4_io.cpp — see px4_io.hpp (plan Task 10).
#include "px4_io.hpp"

#include <limits>

namespace landing_offboard {

namespace {
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

px4_msgs::msg::TrajectorySetpoint unusedSetpoint(float yaw) {
  px4_msgs::msg::TrajectorySetpoint sp;
  sp.timestamp = 0;
  sp.position = {kNaN, kNaN, kNaN};
  sp.velocity = {kNaN, kNaN, kNaN};
  sp.acceleration = {kNaN, kNaN, kNaN};
  sp.jerk = {kNaN, kNaN, kNaN};
  sp.yaw = yaw;
  sp.yawspeed = kNaN;
  return sp;
}

px4_msgs::msg::VehicleCommand command(uint32_t cmd) {
  px4_msgs::msg::VehicleCommand c;
  c.timestamp = 0;
  c.command = cmd;
  c.target_system = 1;
  c.target_component = 1;
  c.source_system = 1;
  c.source_component = 1;
  c.from_external = true;
  return c;
}
}  // namespace

px4_msgs::msg::OffboardControlMode makeOffboardMode(landing_core::Command::Kind k) {
  px4_msgs::msg::OffboardControlMode m;
  m.timestamp = 0;
  m.velocity = (k == landing_core::Command::Kind::Velocity);
  m.position = !m.velocity;
  m.acceleration = m.attitude = m.body_rate = m.thrust_and_torque = m.direct_actuator = false;
  return m;
}

px4_msgs::msg::TrajectorySetpoint makeHoldSetpoint(const Eigen::Vector3d& p_N, float yaw) {
  auto sp = unusedSetpoint(yaw);
  sp.position = {static_cast<float>(p_N.x()), static_cast<float>(p_N.y()), static_cast<float>(p_N.z())};
  return sp;
}

px4_msgs::msg::TrajectorySetpoint makeVelocitySetpoint(const Eigen::Vector3d& v_N, float yaw) {
  auto sp = unusedSetpoint(yaw);
  sp.velocity = {static_cast<float>(v_N.x()), static_cast<float>(v_N.y()), static_cast<float>(v_N.z())};
  return sp;
}

px4_msgs::msg::VehicleCommand makeSetModeHold() {
  auto c = command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);  // 176
  c.param1 = 1.0f;  // custom mode
  c.param2 = 4.0f;  // AUTO
  c.param3 = 3.0f;  // LOITER
  return c;
}

px4_msgs::msg::VehicleCommand makeDisarm() {
  auto c = command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM);  // 400
  c.param1 = 0.0f;
  return c;
}

}  // namespace landing_offboard
