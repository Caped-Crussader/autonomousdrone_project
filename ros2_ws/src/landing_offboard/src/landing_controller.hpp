// landing_controller.hpp — the ROS-free core of landing_offboard_node (plan Task 10).
//
// It owns the measurement gate, the pad estimator and the FSM from landing_core, and the
// time buffers of PX4 data. The node only converts messages and calls these methods. All
// times are node-clock seconds (sim time in SITL); every call is made in time order, with
// the current time. If that time jumps back by more than clock_back_tolerance_s (sim world
// restarted, system clock stepped), everything learned so far is discarded: ages against
// the old clock would be negative, i.e. look perfectly fresh.
//
// 6DOF sample (stamp s.t):
//   t = s.t - sensor_latency_s; q_NB at t (sample skipped if PX4 data is missing);
//   z = padRelNed, R = covPosNed; advance the filter to t; gate(maha^2, reinit allowed only
//   above the commit height); Accept -> initialize or update; ReinitEstimator -> initialize.
//   An accepted sample also latches the pad altitude (NED z) and the pad orientation R_NM
//   for the bearing path. Both are forgotten when PX4 arms: a new flight, a new height datum.
// Advancing the filter, and tick()'s extrapolation, use the drone displacement integrated
//   from every PX4 velocity received (process.md §7: r' = v_pad - v_drone), not one velocity
//   times the gap. Across a sensor gap the difference would look like a moving pad.
// 1668 bearing (at most one per bearing_min_interval_s):
//   height above the pad = pad altitude minus drone z. Pad altitude: from 6DOF once seen;
//   before that home altitude + pad_below_home_m (home = PX4's local z when it armed on the
//   ground; without it, bearings are rejected), or with pad_altitude_from_home = false the
//   local origin + pad_below_home_m. pad = ray * h / ray.z, minus R_NM * beacon_M once R_NM
//   is known (the 0.29 m offset of 1668), else uncorrected. Staleness and innovation gates.
//   A bearing accepted within bearing_fresh_s makes bearing_fresh true. It is fused into the
//   estimator only while 6DOF is NOT trusted; while 6DOF is trusted it serves as a
//   consistency check (process.md §6), so TRACK can fall back to HOMING when 6DOF drops.
// tick(now), 50 Hz:
//   r_N for the FSM is extrapolated to now read-only: the filter itself stays at its own
//   time, so a later sample with an earlier stamp is still applied at its own time.
//   Non-finite values make the estimate invalid (the FSM then holds). On entering SEARCH
//   (engagement) a stale estimate (older than estimate_fresh_s) is discarded.
// Setpoints:
//   Velocity -> velocity setpoint. TOUCHDOWN (Disarm) -> keep descending at the commit rate:
//   PX4 treats a position hold even slightly above the drone as a take-off request, clears
//   `landed` and then refuses to disarm. Anything else -> position hold.
//   The hold position and yaw follow the drone unless PX4 is armed AND in Offboard (PX4 stays
//   in Offboard after a landing disarms it), so engaging or arming never sends the drone to
//   an old position. Once engaged they are latched, and moved along with any EKF reset; the
//   hold position is re-latched when velocity control ends (zero velocity until PX4 has a
//   valid position for that).
// GPS approach (landing_core/approach.hpp): only after startApproach(). It works while PX4 is in
//   Hold, i.e. while the FSM is IDLE, and ends when PX4 is in Offboard, where the FSM starts. It
//   uses PX4's status and position only while they are younger than px4_stale_s; the landing
//   itself does not look at that limit.
// PX4 commands: Hold is requested again every command_repeat_s until PX4 has left Offboard,
//   Disarm until it has disarmed: /fmu/in is best effort, so a single command can get lost.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "landing_core/approach.hpp"
#include "landing_core/estimator.hpp"
#include "landing_core/fsm.hpp"
#include "landing_core/frames.hpp"
#include "landing_core/gate.hpp"
#include "landing_core/time_buffer.hpp"
#include "landing_core/types.hpp"

namespace landing_offboard {

struct ControllerConfig {
  landing_core::GateConfig gate;
  landing_core::EstimatorConfig estimator;
  landing_core::FsmConfig fsm;
  landing_core::ApproachConfig approach;  // its command_repeat_s is overwritten with the one below
  landing_core::MountConfig mount{landing_core::vendorR_BS(), Eigen::Vector3d(0, 0, 0.127)};
  double sensor_latency_s = 0.003;  // subtracted from sensor stamps (process.md §7)
  uint32_t bearing_id = 1668;
  Eigen::Vector3d beacon_M = Eigen::Vector3d(0.0, -0.015, 0.29);  // 1668 in the pad map
  double bearing_min_interval_s = 0.04;  // must stay below fsm.descent_fresh_s - latency
  double bearing_fresh_s = 0.1;  // "1668 still accepted"; must exceed bearing_min_interval_s
  // Pad altitude until 6DOF is seen (process.md §5: the home altitude). Home, and PX4's local
  // origin, are the body's height at rest on the take-off surface, so pad_below_home_m is the
  // body's height above that surface minus the pad top's height above it (NED: + = lower).
  bool pad_altitude_from_home = true;
  double pad_below_home_m = 0.0;
  double command_repeat_s = 0.5;         // repeated PX4 commands: at most this often
  double px4_stale_s = 1.5;              // approach only: older PX4 status or position counts as missing
  double clock_back_tolerance_s = 0.1;
  double buffer_span_s = 2.0;
};

struct LocalPosition {
  Eigen::Vector3d p_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_N = Eigen::Vector3d::Zero();
  bool xy_valid = false, z_valid = false, v_xy_valid = false, v_z_valid = false;
  uint8_t vxy_reset_counter = 0, vz_reset_counter = 0;
  // EKF position / heading resets: new value = old value + delta (of the latest reset).
  uint8_t xy_reset_counter = 0, z_reset_counter = 0, heading_reset_counter = 0;
  Eigen::Vector2d delta_xy = Eigen::Vector2d::Zero();
  double delta_z = 0.0, delta_heading = 0.0;
  double heading = 0.0;  // rad, NED yaw
  // Where the local origin is on the globe, and how good that is (approach only).
  bool xy_global = false, z_global = false, dead_reckoning = false;
  double ref_lat_deg = 0.0, ref_lon_deg = 0.0, ref_alt_m = 0.0, eph_m = 0.0;
};

struct TickOutput {
  landing_core::Command cmd;      // what the FSM asked for
  landing_core::State state = landing_core::State::IDLE;
  bool state_changed = false;
  bool velocity = false;          // true: velocity setpoint velocity_N, false: hold at hold_N
  Eigen::Vector3d velocity_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d hold_N = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  bool hold_valid = false;        // false until a local position has been received
  std::optional<landing_core::Command::Kind> vehicle_command;  // SetModeHold / Disarm: send now
  bool r_valid = false;
  Eigen::Vector3d r_N = Eigen::Vector3d::Zero();  // pad minus drone, as given to the FSM
  std::optional<landing_core::ApproachCommand> approach_command;  // send now
  landing_core::ApproachState approach_state = landing_core::ApproachState::OFF;
  bool approach_changed = false;
  std::string approach_reason;    // why it ended; "" while it runs
};

struct ControllerStats {
  int poses = 0, poses_no_pixhawk_data = 0;
  int verdicts[7] = {0, 0, 0, 0, 0, 0, 0};  // indexed by landing_core::Verdict
  int bearings = 0, bearings_accepted = 0, bearings_fused = 0, bearings_rejected = 0;
  int estimator_resets = 0, clock_resets = 0;
};

class LandingController {
 public:
  explicit LandingController(ControllerConfig c);

  void onAttitude(double t, const Eigen::Quaterniond& q_NB);
  void onLocalPosition(double t, const LocalPosition& lp);
  void onVehicleStatus(bool armed, bool offboard_active, bool hold_active = false);
  void onLandDetected(bool landed);
  void onPx4Target(const landing_core::GlobalPoint& target);  // where PX4 is flying to in Hold
  void onPose(double now, const landing_core::PoseSample& s);      // s.t = message stamp
  void onBearing(double now, const landing_core::BearingSample& b);  // ids other than bearing_id ignored
  std::string startApproach(double now);  // "" = started, else the reason for refusing
  TickOutput tick(double now);

  const landing_core::PadEstimator& estimator() const { return est_; }
  const landing_core::MeasurementGate& gate() const { return gate_; }
  landing_core::State state() const { return fsm_.state(); }
  landing_core::ApproachState approachState() const { return approach_.state(); }
  const ControllerStats& stats() const { return stats_; }
  const ControllerConfig& config() const { return c_; }

 private:
  void checkClock(double now);
  bool bearingFresh(double now) const;
  landing_core::ApproachInputs approachInputs(double now) const;
  void tickApproach(double now, TickOutput& out);
  std::optional<double> padAltitude() const;  // NED z of the pad top; nullopt if unknown
  // Drone displacement (NED) since the first PX4 velocity, at time t; uses the newest velocity
  // beyond the newest sample. nullopt without data or before the buffered span.
  std::optional<Eigen::Vector3d> displacementAt(double t) const;
  // Advance `est` to t over the integrated displacement. disp_at_est is the displacement at
  // the filter's own time and moves along with it.
  void advance(landing_core::PadEstimator& est, Eigen::Vector3d& disp_at_est, double t) const;

  ControllerConfig c_;
  landing_core::MeasurementGate gate_;
  landing_core::PadEstimator est_;
  landing_core::LandingFsm fsm_;
  landing_core::ApproachManager approach_;
  landing_core::TimeBuffer<Eigen::Quaterniond> att_;
  landing_core::TimeBuffer<Eigen::Vector3d> pos_, vel_;
  landing_core::TimeBuffer<Eigen::Vector3d> disp_;  // integral of vel_ (trapezoid)
  Eigen::Vector3d disp_sum_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d disp_est_ = Eigen::Vector3d::Zero();  // displacement at est_.time()
  std::optional<LocalPosition> lp_last_;
  std::optional<double> t_last_call_;
  std::optional<double> t_lpos_, t_status_;  // when lp_last_ and the PX4 status arrived
  std::optional<landing_core::GlobalPoint> px4_target_;
  bool armed_ = false, offboard_ = false, hold_ = false, landed_ = false;
  std::optional<double> home_z_N_;          // local z when PX4 armed on the ground
  std::optional<double> pad_z_N_;           // from 6DOF, this flight
  std::optional<Eigen::Matrix3d> R_NM_;     // pad orientation, from 6DOF, this flight
  std::optional<double> t_bearing_eval_;    // last bearing evaluated (decimation)
  std::optional<double> t_bearing_accepted_;
  // setpoint latches
  bool have_hold_ = false;
  Eigen::Vector3d hold_N_ = Eigen::Vector3d::Zero();
  double yaw_ = 0.0;
  bool relatch_hold_ = false;               // velocity control has moved the drone off hold_N_
  bool hold_requested_ = false;             // SetModeHold until PX4 leaves Offboard
  std::optional<double> t_last_vehicle_cmd_;
  std::optional<landing_core::Command::Kind> last_vehicle_cmd_;
  landing_core::State state_reported_ = landing_core::State::IDLE;
  landing_core::ApproachState approach_reported_ = landing_core::ApproachState::OFF;
  bool approach_started_ = false;           // since the last tick
  ControllerStats stats_;
};

}  // namespace landing_offboard
