// landing_controller.hpp — the ROS-free core of landing_offboard_node (plan Task 10).
//
// It owns the measurement gate, the pad estimator and the FSM from landing_core, and the
// time buffers of PX4 data. The node only converts messages and calls these methods. All
// times are node-clock seconds (sim time in SITL), and every input is stamped on receipt.
//
// 6DOF sample (stamp s.t):
//   t = s.t - sensor_latency_s; q_NB and v_drone are interpolated at t (skipped if missing);
//   z = padRelNed, R = covPosNed; predict(t); gate(maha^2, reinit_allowed = h > commit);
//   Accept -> initialize or update; ReinitEstimator -> initialize. An accepted sample also
//   latches the pad altitude (NED z) and the pad orientation R_NM for the bearing path.
// 1668 bearing (at most one per bearing_min_interval_s):
//   height above the pad = pad altitude (6DOF-derived, else pad_altitude_fallback_m)
//   minus drone z; pad = ray * h / ray.z, minus R_NM * beacon_M once R_NM is known (the
//   0.29 m offset of 1668), else uncorrected. Staleness and innovation gates. An accepted
//   bearing keeps bearing_fresh true. It is fused into the estimator only while 6DOF is
//   NOT trusted; while 6DOF is trusted it serves as a consistency check (process.md §6),
//   so TRACK can fall back to HOMING when 6DOF drops.
// tick(now), 50 Hz:
//   r_N for the FSM = r + (v_pad - v_drone)(now - t_filter), read-only: the filter is never
//   advanced to "now", so a later sample with an earlier stamp is still applied at its own
//   time. Non-finite values make the estimate invalid (the FSM then holds).
//   On entering SEARCH (engagement) a stale estimate (older than estimate_fresh_s) is
//   discarded, and the gate is reset.
// Setpoints: Velocity -> velocity setpoint; anything else -> position hold. The hold
//   position and the yaw follow the drone while PX4 is not in Offboard, so engaging never
//   jumps to an old position; in Offboard the yaw stays latched and the hold position is
//   re-latched whenever the command changes from Velocity to a hold.
#pragma once

#include <cstdint>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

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
  landing_core::MountConfig mount{landing_core::vendorR_BS(), Eigen::Vector3d(0, 0, 0.127)};
  double sensor_latency_s = 0.003;  // subtracted from sensor stamps (process.md §7)
  uint32_t bearing_id = 1668;
  Eigen::Vector3d beacon_M = Eigen::Vector3d(0.0, -0.015, 0.29);  // 1668 in the pad map
  double bearing_min_interval_s = 0.04;  // must stay below fsm.descent_fresh_s - latency
  double pad_altitude_fallback_m = 0.0;  // pad NED z in the PX4 local frame before 6DOF
  double command_repeat_s = 0.5;         // repeated Disarm commands: at most this often
  double buffer_span_s = 2.0;
};

struct LocalPosition {
  Eigen::Vector3d p_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_N = Eigen::Vector3d::Zero();
  bool xy_valid = false, z_valid = false, v_xy_valid = false, v_z_valid = false;
  uint8_t vxy_reset_counter = 0, vz_reset_counter = 0;
  double heading = 0.0;  // rad, NED yaw
};

struct TickOutput {
  landing_core::Command cmd;      // what the FSM asked for
  landing_core::State state = landing_core::State::IDLE;
  bool state_changed = false;
  bool velocity = false;          // true: velocity setpoint, false: position hold
  Eigen::Vector3d velocity_N = Eigen::Vector3d::Zero();
  Eigen::Vector3d hold_N = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  bool hold_valid = false;        // false until a local position has been received
  std::optional<landing_core::Command::Kind> vehicle_command;  // SetModeHold / Disarm, send now
  bool r_valid = false;
  Eigen::Vector3d r_N = Eigen::Vector3d::Zero();  // pad minus drone, as given to the FSM
};

struct ControllerStats {
  int poses = 0, poses_no_pixhawk_data = 0;
  int verdicts[7] = {0, 0, 0, 0, 0, 0, 0};  // indexed by landing_core::Verdict
  int bearings = 0, bearings_accepted = 0, bearings_fused = 0, bearings_rejected = 0;
  int estimator_resets = 0;
};

class LandingController {
 public:
  explicit LandingController(ControllerConfig c);

  void onAttitude(double t, const Eigen::Quaterniond& q_NB);
  void onLocalPosition(double t, const LocalPosition& lp);
  void onVehicleStatus(bool armed, bool offboard_active);
  void onLandDetected(bool landed);
  void onPose(double now, const landing_core::PoseSample& s);      // s.t = message stamp
  void onBearing(double now, const landing_core::BearingSample& b);  // ids other than bearing_id ignored
  TickOutput tick(double now);

  const landing_core::PadEstimator& estimator() const { return est_; }
  const landing_core::MeasurementGate& gate() const { return gate_; }
  landing_core::State state() const { return fsm_.state(); }
  const ControllerStats& stats() const { return stats_; }
  const ControllerConfig& config() const { return c_; }

 private:
  bool bearingFresh(double now) const;

  ControllerConfig c_;
  landing_core::MeasurementGate gate_;
  landing_core::PadEstimator est_;
  landing_core::LandingFsm fsm_;
  landing_core::TimeBuffer<Eigen::Quaterniond> att_;
  landing_core::TimeBuffer<Eigen::Vector3d> pos_, vel_;
  std::optional<LocalPosition> lp_last_;
  bool armed_ = false, offboard_ = false, landed_ = false;
  std::optional<double> pad_z_N_;           // from 6DOF
  std::optional<Eigen::Matrix3d> R_NM_;     // pad orientation, from 6DOF
  std::optional<double> t_bearing_eval_;    // last bearing evaluated (decimation)
  std::optional<double> t_bearing_accepted_;
  // setpoint latches
  bool have_hold_ = false;
  Eigen::Vector3d hold_N_ = Eigen::Vector3d::Zero();
  double yaw_ = 0.0;
  bool last_was_velocity_ = false;
  std::optional<double> t_last_vehicle_cmd_;
  std::optional<landing_core::Command::Kind> last_vehicle_cmd_;
  ControllerStats stats_;
};

}  // namespace landing_offboard
