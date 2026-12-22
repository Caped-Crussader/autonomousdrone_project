// px4_io.hpp — pure PX4 message builders for approach A (plan Task 10), testable without a
// running ROS graph.
//
// Every message has timestamp = 0: PX4 then stamps it on receipt. Any other value is shifted
// by the XRCE agent's clock offset and can look stale under sim time (plan Global
// Constraints, Review Focus #4). Commands go to system 1 / component 1 from system 1 /
// component 1, with from_external = true.
#pragma once

#include <Eigen/Core>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

#include "landing_core/fsm.hpp"

namespace landing_offboard {

// Velocity control for Command::Velocity, position control for every other kind. The node
// passes the kind of setpoint it streams (LandingController::TickOutput::velocity).
px4_msgs::msg::OffboardControlMode makeOffboardMode(landing_core::Command::Kind k);
// Position hold at p_N (NED); velocity, acceleration, jerk and yaw rate NaN (= unused).
px4_msgs::msg::TrajectorySetpoint makeHoldSetpoint(const Eigen::Vector3d& p_N, float yaw);
// Velocity v_N (NED, +z down); position, acceleration, jerk and yaw rate NaN.
px4_msgs::msg::TrajectorySetpoint makeVelocitySetpoint(const Eigen::Vector3d& v_N, float yaw);
// VEHICLE_CMD_DO_SET_MODE (176): param1 = 1 (custom mode), param2 = 4 (AUTO), param3 = 3 (LOITER).
px4_msgs::msg::VehicleCommand makeSetModeHold();
// VEHICLE_CMD_COMPONENT_ARM_DISARM (400): param1 = 0 (disarm, not forced).
px4_msgs::msg::VehicleCommand makeDisarm();

}  // namespace landing_offboard
