// landing_core fsm — see fsm.hpp and process.md §8.
#include "landing_core/fsm.hpp"

#include <algorithm>
#include <cmath>

namespace landing_core {

const char* toString(State s) {
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::SEARCH: return "SEARCH";
    case State::HOMING: return "HOMING";
    case State::TRACK: return "TRACK";
    case State::COMMIT: return "COMMIT";
    case State::TOUCHDOWN: return "TOUCHDOWN";
    case State::RECOVER: return "RECOVER";
    case State::EXIT: return "EXIT";
  }
  return "?";
}

LandingFsm::LandingFsm(FsmConfig c) : c_(c) {}

State LandingFsm::state() const { return state_; }

double LandingFsm::timeInState(double t) const { return t - t_enter_; }

void LandingFsm::enter(State s, double t) {
  state_ = s;
  t_enter_ = t;
  integral_.setZero();  // integral reset on every state change
  if (s == State::HOMING) {
    t_bearing_last_ = t;
    t_at_floor_.reset();
  }
  if (s == State::COMMIT) commit_final_ = false;
}

Command LandingFsm::step(const FsmInputs& in) {
  const double t = in.t;
  const bool engaged = in.armed && in.offboard_active;
  if (await_disengage_ && !engaged) await_disengage_ = false;

  // ---- 1. transitions out of the current state
  switch (state_) {
    case State::IDLE:
      if (engaged && !await_disengage_) enter(State::SEARCH, t);
      break;

    case State::SEARCH:
      if (!engaged) enter(State::IDLE, t);
      else if (in.sixdof_trusted) enter(State::TRACK, t);
      else if (in.bearing_fresh) enter(State::HOMING, t);
      else if (timeInState(t) >= c_.search_timeout_s) enter(State::EXIT, t);
      break;

    case State::HOMING: {
      if (!engaged) {
        enter(State::IDLE, t);
        break;
      }
      if (in.sixdof_trusted) {
        enter(State::TRACK, t);
        break;
      }
      if (in.bearing_fresh) t_bearing_last_ = t;
      if (in.h_sensor <= c_.homing_floor_m + 0.3) {
        if (!t_at_floor_) t_at_floor_ = t;
      } else {
        t_at_floor_.reset();
      }
      if (t - t_bearing_last_ >= c_.bearing_lost_s) {
        enter(State::RECOVER, t);
      } else if (t_at_floor_ && t - *t_at_floor_ >= c_.homing_floor_timeout_s) {
        enter(State::EXIT, t);
      }
      break;
    }

    case State::TRACK: {
      if (!engaged) {
        enter(State::IDLE, t);
        break;
      }
      if (!in.sixdof_trusted) {
        enter(in.bearing_fresh ? State::HOMING : State::RECOVER, t);
        break;
      }
      // COMMIT has no abort, so it is entered only on FRESH data (descent_fresh_s), not on
      // an estimate that is merely still valid (estimate_fresh_s) or still "trusted".
      const bool estimate_fresh = in.estimate_valid && in.estimate_age_s <= c_.descent_fresh_s;
      const double v_rel = (in.v_drone_N.head<2>() - in.v_pad_N.head<2>()).norm();
      if (estimate_fresh && in.h_sensor <= c_.commit_height_m + 0.02 && in.r_N.head<2>().norm() < c_.commit_exy_m &&
          v_rel < c_.commit_vrel_m_s) {
        enter(State::COMMIT, t);
      }
      break;
    }

    case State::COMMIT:
      // No abort below the commit height for sensor loss; only for mode loss / disarm, and,
      // if commit_abort_exy_m is set, for being blown off the pad while still airborne.
      if (in.estimate_valid && in.h_sensor < c_.commit_abort_min_h_m) commit_final_ = true;
      if (!engaged) enter(State::IDLE, t);
      else if (in.landed) enter(State::TOUCHDOWN, t);
      else if (c_.commit_abort_exy_m > 0.0 && !commit_final_ && in.estimate_valid &&
               in.r_N.head<2>().norm() > c_.commit_abort_exy_m)
        enter(State::RECOVER, t);
      break;

    case State::TOUCHDOWN:
      // Disarmed (done), or PX4 left Offboard: leaving Offboard for any reason -> IDLE
      // (process.md §8). PX4's own COM_DISARM_LAND still disarms on the ground.
      if (!in.armed || !in.offboard_active) enter(State::IDLE, t);
      break;

    case State::RECOVER:
      if (!engaged) enter(State::IDLE, t);
      else if (in.sixdof_trusted) enter(State::TRACK, t);
      else if (in.bearing_fresh) enter(State::HOMING, t);
      else if (timeInState(t) >= c_.recover_timeout_s) enter(State::EXIT, t);
      break;

    case State::EXIT:
      // One-shot: command PX4 Hold, then IDLE. If the pilot (or a failsafe) already took
      // PX4 out of Offboard, do not override their mode choice.
      enter(State::IDLE, t);
      t_prev_ = t;
      if (engaged) {
        await_disengage_ = true;
        return Command{Command::Kind::SetModeHold, Eigen::Vector3d::Zero()};
      }
      return Command{Command::Kind::HoldPosition, Eigen::Vector3d::Zero()};
  }

  // ---- 2. command for the resulting state
  const Command cmd = commandFor(in);
  t_prev_ = t;
  return cmd;
}

Command LandingFsm::commandFor(const FsmInputs& in) {
  const double dt = t_prev_ ? std::clamp(in.t - *t_prev_, 0.0, 0.1) : 0.0;
  const Eigen::Vector2d e = in.r_N.head<2>();
  const Eigen::Vector2d v_pad = in.v_pad_N.head<2>();
  const double h = in.h_sensor;

  Command cmd;
  switch (state_) {
    case State::IDLE:
    case State::SEARCH:
    case State::EXIT:
      cmd.kind = Command::Kind::HoldPosition;
      return cmd;

    case State::TOUCHDOWN:
      cmd.kind = Command::Kind::Disarm;
      return cmd;

    case State::HOMING:
    case State::TRACK: {
      const bool estimate_ok = in.estimate_valid && in.estimate_age_s <= c_.estimate_fresh_s;
      if (!estimate_ok) {
        cmd.kind = Command::Kind::HoldPosition;
        return cmd;
      }
      // PI on the horizontal error (uses the integral up to the previous step).
      Eigen::Vector2d u = c_.kp * e + c_.ki * integral_;
      if (u.norm() > c_.vrel_max_m_s) u *= c_.vrel_max_m_s / u.norm();
      integral_ = (integral_ + e * dt).cwiseMax(-c_.i_limit).cwiseMin(c_.i_limit);

      // Descend only inside the cone, on fresh data (not merely "still trusted"), and in
      // TRACK only while not drifting relative to the pad (process.md §8).
      const bool in_cone = e.norm() < std::max(c_.cone_min_m, c_.cone_slope * h);
      const bool fresh = in.estimate_age_s <= c_.descent_fresh_s;
      const double v_rel = (in.v_drone_N.head<2>() - v_pad).norm();
      double vz = 0.0;
      if (in_cone && fresh) {
        if (state_ == State::HOMING && h > c_.homing_floor_m) {
          vz = std::min(c_.homing_descent_max_m_s, 0.3 * (h - c_.homing_floor_m) + 0.2);
        } else if (state_ == State::TRACK && h > c_.commit_height_m + 0.02 &&
                   v_rel < c_.track_descent_vrel_max_m_s) {
          vz = std::clamp(0.5 * (h - c_.commit_height_m), c_.track_descent_min_m_s, c_.track_descent_max_m_s);
        }
      }
      cmd.kind = Command::Kind::Velocity;
      cmd.v_N << v_pad + u, vz;
      return cmd;
    }

    case State::COMMIT:
      cmd.kind = Command::Kind::Velocity;
      cmd.v_N << v_pad + c_.kp * e, c_.commit_descent_m_s;
      return cmd;

    case State::RECOVER:
      cmd.kind = Command::Kind::Velocity;
      cmd.v_N << v_pad, -c_.recover_climb_m_s;
      return cmd;
  }
  return cmd;
}

}  // namespace landing_core
