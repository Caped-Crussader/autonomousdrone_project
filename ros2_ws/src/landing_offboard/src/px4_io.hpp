// px4_io.hpp — pure PX4 message builders for approach A (plan Task 10), testable without a
// running ROS graph.
//
// Every message has timestamp = 0: PX4 then stamps it on receipt. Any other value is shifted
// by the XRCE agent's clock offset and can look stale under sim time (plan Global
// Constraints, Review Focus #4). Commands go to system 1 / component 1 from system 1 /
// component 1, with from_external = true.
#pragma once

#include <optional>

#include <Eigen/Core>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/position_setpoint_triplet.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "landing_core/approach.hpp"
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
// The next three are for the GPS approach. Send them only while PX4 is in Hold: each changes the mode.
// VEHICLE_CMD_DO_REPOSITION (192): fly to this point and stay there, in Hold. The altitude is above
// sea level. PX4 also acknowledges a target outside its geofence, and then does not fly there.
px4_msgs::msg::VehicleCommand makeFlyTo(double lat_deg, double lon_deg, double alt_amsl_m, double speed_m_s);
// The same command with every value NaN: stop here. (makeSetModeHold() would not stop it: PX4 is
// already in Hold.)
px4_msgs::msg::VehicleCommand makeStop();
// VEHICLE_CMD_DO_SET_MODE (176): param1 = 1 (custom mode), param2 = 6 (OFFBOARD).
px4_msgs::msg::VehicleCommand makeRequestOffboard();

// What PX4 says, for the GPS approach.
// In Hold because somebody chose it. In a failsafe (RC lost, battery low) PX4 also holds, for
// COM_FAIL_ACT_T, before it returns or lands. It would take any mode request in that time as
// "the pilot has taken over", and drop the failsafe.
bool inHold(const px4_msgs::msg::VehicleStatus& s);
// Where PX4 is flying to; nullopt if it has no target (e.g. in Offboard).
std::optional<landing_core::GlobalPoint> px4Target(const px4_msgs::msg::PositionSetpointTriplet& m);

}  // namespace landing_offboard
