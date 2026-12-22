// landing_core/fsm.hpp — landing state machine and control law (process.md §8).
//
// step() order: (1) transitions out of the current state, (2) the command for the
// resulting state. EXIT is a one-step hold; the next step emits SetModeHold once and
// returns to IDLE. After EXIT the FSM does not re-engage until it has seen Offboard
// (or arming) drop, because PX4 needs a moment to leave Offboard after the Hold command.
//
// Commands are NED velocities (+z = down).
#pragma once

#include <optional>

#include <Eigen/Core>

namespace landing_core {

enum class State { IDLE, SEARCH, HOMING, TRACK, COMMIT, TOUCHDOWN, RECOVER, EXIT };
const char* toString(State s);

struct FsmConfig {
  double homing_floor_m = 5.0;
  double homing_floor_timeout_s = 10.0;
  double commit_height_m = 0.35;
  double commit_exy_m = 0.04;
  double commit_vrel_m_s = 0.10;
  double cone_min_m = 0.08;
  double cone_slope = 0.2;
  double search_timeout_s = 30.0;
  double bearing_lost_s = 0.5;
  double recover_timeout_s = 3.0;
  double recover_climb_m_s = 0.5;
  double commit_descent_m_s = 0.35;
  double homing_descent_max_m_s = 1.0;
  double track_descent_max_m_s = 0.8;
  double track_descent_min_m_s = 0.1;
  double kp = 1.0;
  double ki = 0.1;
  double i_limit = 0.5;
  double vrel_max_m_s = 2.0;
  double estimate_fresh_s = 1.0;
  // HOMING/TRACK descend only while the estimate was updated within this time (2 x the
  // gate's 30 ms staleness). sixdof_trusted lingers for lost_s (0.3 s) after the last
  // accepted sample; this stops descent on stale data before the FSM leaves TRACK.
  // TRACK -> COMMIT (no abort after it) also requires this freshness.
  double descent_fresh_s = 0.06;
  // TRACK descends only while |v_drone_xy - v_pad_xy| is below this (process.md §8,
  // "and while |v_rel_xy| is small"). Starting value; tune in SITL.
  double track_descent_vrel_max_m_s = 0.3;
  // COMMIT -> RECOVER (climb, look again) when the horizontal error exceeds this: a gust has
  // blown the drone off the pad. 0 = never, as process.md §8 says; landing.yaml sets it.
  // Losing the sensor is normal in COMMIT and never aborts it.
  double commit_abort_exy_m = 0.0;
  // ... but only while the sensor has not yet been lower than this in this COMMIT. Next to the
  // pad, or on it, the blind estimate may drift, and a climb would be a take-off.
  double commit_abort_min_h_m = 0.15;
};

struct FsmInputs {
  double t = 0.0;
  bool armed = false;
  bool offboard_active = false;
  bool landed = false;
  bool sixdof_trusted = false;
  bool bearing_fresh = false;
  bool estimate_valid = false;
  double estimate_age_s = 0.0;  // time since the last measurement update of the estimator
  Eigen::Vector3d r_N = Eigen::Vector3d::Zero();       // pad minus drone, NED
  Eigen::Vector3d v_pad_N = Eigen::Vector3d::Zero();   // pad velocity, NED
  Eigen::Vector3d v_drone_N = Eigen::Vector3d::Zero(); // drone velocity, NED
  double h_sensor = 0.0;                               // sensor height above pad [m]
};

struct Command {
  enum class Kind { HoldPosition, Velocity, SetModeHold, Disarm } kind = Kind::HoldPosition;
  Eigen::Vector3d v_N = Eigen::Vector3d::Zero();  // NED, +z = down
};

class LandingFsm {
 public:
  explicit LandingFsm(FsmConfig c);
  Command step(const FsmInputs& in);
  State state() const;
  double timeInState(double t) const;
  const FsmConfig& config() const { return c_; }

 private:
  void enter(State s, double t);
  Command commandFor(const FsmInputs& in);

  FsmConfig c_;
  State state_ = State::IDLE;
  double t_enter_ = 0.0;
  std::optional<double> t_prev_;
  bool await_disengage_ = false;          // set by EXIT; cleared when Offboard/arming drops
  double t_bearing_last_ = 0.0;           // last step with bearing_fresh (HOMING)
  std::optional<double> t_at_floor_;      // HOMING: since when at the homing floor
  bool commit_final_ = false;             // COMMIT: has been below commit_abort_min_h_m
  Eigen::Vector2d integral_ = Eigen::Vector2d::Zero();
};

}  // namespace landing_core
