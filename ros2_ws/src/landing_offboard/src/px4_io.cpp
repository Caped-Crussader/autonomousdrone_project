// px4_io.cpp — see px4_io.hpp (plan Task 10).
#include "px4_io.hpp"

#include <cmath>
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

px4_msgs::msg::VehicleCommand makeStop() {
  auto c = command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION);  // 192
  c.param1 = c.param3 = c.param4 = c.param7 = kNaN;
  c.param5 = c.param6 = std::numeric_limits<double>::quiet_NaN();
  c.param2 = 1.0f;  // "switch to Hold": PX4 refuses the command without it
  return c;
}

px4_msgs::msg::VehicleCommand makeFlyTo(double lat_deg, double lon_deg, double alt_amsl_m, double speed_m_s) {
  auto c = makeStop();
  c.param1 = static_cast<float>(speed_m_s);
  c.param5 = lat_deg;
  c.param6 = lon_deg;
  c.param7 = static_cast<float>(alt_amsl_m);
  return c;
}

px4_msgs::msg::VehicleCommand makeRequestOffboard() {
  auto c = command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);  // 176
  c.param1 = 1.0f;  // custom mode
  c.param2 = 6.0f;  // OFFBOARD
  return c;
}

bool inHold(const px4_msgs::msg::VehicleStatus& s) {
  return s.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER && !s.failsafe;
}

std::optional<landing_core::GlobalPoint> px4Target(const px4_msgs::msg::PositionSetpointTriplet& m) {
  if (!m.current.valid || !std::isfinite(m.current.lat) || !std::isfinite(m.current.lon)) return std::nullopt;
  return landing_core::GlobalPoint{m.current.lat, m.current.lon, m.current.alt};
}

}  // namespace landing_offboard
