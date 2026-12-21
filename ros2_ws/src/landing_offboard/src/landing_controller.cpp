// landing_controller.cpp — see landing_controller.hpp (plan Task 10).
#include "landing_controller.hpp"

#include <algorithm>
#include <cmath>

namespace landing_offboard {

using landing_core::Command;
using landing_core::State;
using landing_core::Verdict;

LandingController::LandingController(ControllerConfig c)
    : c_(std::move(c)),
      gate_(c_.gate),
      est_(c_.estimator),
      fsm_(c_.fsm),
      att_(c_.buffer_span_s),
      pos_(c_.buffer_span_s),
      vel_(c_.buffer_span_s) {}

void LandingController::onAttitude(double t, const Eigen::Quaterniond& q_NB) {
  if (!std::isfinite(t) || !q_NB.coeffs().allFinite() || q_NB.norm() < 1e-6) return;
  att_.push(t, q_NB.normalized());
}

void LandingController::onLocalPosition(double t, const LocalPosition& lp) {
  // A message with any non-finite value is dropped whole: nothing downstream sees NaN.
  if (!std::isfinite(t) || !lp.p_N.allFinite() || !lp.v_N.allFinite() || !std::isfinite(lp.heading)) return;
  if (lp_last_ && (lp.vxy_reset_counter != lp_last_->vxy_reset_counter ||
                   lp.vz_reset_counter != lp_last_->vz_reset_counter)) {
    if (est_.initialized()) est_.inflateVelocity();  // EKF velocity reset (process.md §7)
  }
  if (lp.xy_valid && lp.z_valid) pos_.push(t, lp.p_N);
  if (lp.v_xy_valid && lp.v_z_valid) vel_.push(t, lp.v_N);
  lp_last_ = lp;
}

void LandingController::onVehicleStatus(bool armed, bool offboard_active) {
  armed_ = armed;
  offboard_ = offboard_active;
}

void LandingController::onLandDetected(bool landed) { landed_ = landed; }

void LandingController::onPose(double now, const landing_core::PoseSample& s) {
  ++stats_.poses;
  const double t = s.t - c_.sensor_latency_s;
  const auto q = att_.at(t);
  const auto v = vel_.at(t);
  if (!q || !v) {
    ++stats_.poses_no_pixhawk_data;
    return;
  }
  landing_core::PoseSample ss = s;
  ss.t = t;
  const Eigen::Vector3d z = landing_core::padRelNed(ss, c_.mount, *q);
  const Eigen::Matrix3d R = landing_core::covPosNed(ss, c_.mount, *q, c_.estimator.meas_floor_m);
  std::optional<double> maha;
  if (est_.initialized()) {
    est_.predict(t, *v);
    if (z.allFinite() && R.allFinite()) maha = est_.mahalanobisSq(z, R);
  }
  const double h = landing_core::sensorHeightAbovePad(z, c_.mount, *q);
  const bool reinit_allowed = std::isfinite(h) && h > c_.fsm.commit_height_m;
  const Verdict verdict = gate_.evaluate(ss, now, maha, reinit_allowed);
  ++stats_.verdicts[static_cast<int>(verdict)];
  if (verdict != Verdict::Accept && verdict != Verdict::ReinitEstimator) return;

  if (verdict == Verdict::Accept && est_.initialized()) {
    est_.update(z, R);
  } else {
    est_.initialize(t, z, R);
  }
  // For the bearing path: pad altitude (NED z of the pad top) and pad orientation.
  if (const auto p = pos_.at(t)) pad_z_N_ = p->z() + z.z();
  R_NM_ = q->toRotationMatrix() * c_.mount.R_BS * ss.q_MS.normalized().toRotationMatrix().transpose();
}

void LandingController::onBearing(double now, const landing_core::BearingSample& b) {
  if (b.id != c_.bearing_id) return;
  ++stats_.bearings;
  const double t = b.t - c_.sensor_latency_s;
  if (t_bearing_eval_ && t >= *t_bearing_eval_ && t - *t_bearing_eval_ < c_.bearing_min_interval_s) return;
  t_bearing_eval_ = t;

  const auto q = att_.at(t);
  const auto p = pos_.at(t);
  const auto v = vel_.at(t);
  if (now - t > c_.gate.stale_s || !q || !p || !v || !std::isfinite(b.x_angle) || !std::isfinite(b.z_angle)) {
    ++stats_.bearings_rejected;
    return;
  }
  // Ray from the sensor, cut at the depth of the beacon below the sensor.
  const Eigen::Vector3d ray = landing_core::bearingRayNed(b, c_.mount, *q);
  const Eigen::Vector3d s_N = *q * c_.mount.t_BS;  // sensor minus body
  const double pad_z = pad_z_N_ ? *pad_z_N_ : c_.pad_altitude_fallback_m;
  const double h_sensor = pad_z - p->z() - s_N.z();  // sensor height above the pad top
  const Eigen::Vector3d offset = R_NM_ ? Eigen::Vector3d(*R_NM_ * c_.beacon_M) : Eigen::Vector3d::Zero();
  const auto hit = landing_core::padRelFromBearing(ray, h_sensor + offset.z());
  if (!hit || !(h_sensor > 0.0)) {
    ++stats_.bearings_rejected;
    return;
  }
  const Eigen::Vector3d m = s_N + *hit - offset;  // pad centre minus body
  const Eigen::Matrix3d R = landing_core::bearingCov(h_sensor, c_.estimator);
  const bool fuse = !gate_.sixdofTrusted(now);
  if (est_.initialized()) {
    // Innovation gate. While 6DOF is trusted this is only a consistency check, so it must
    // not touch the filter: evaluate on a copy.
    landing_core::PadEstimator probe = est_;
    probe.predict(t, *v);
    if (!(probe.mahalanobisSq(m, R) <= c_.gate.chi2_gate)) {
      ++stats_.bearings_rejected;
      return;
    }
    if (fuse) est_ = probe;
  }
  ++stats_.bearings_accepted;
  t_bearing_accepted_ = t;
  if (!fuse) return;
  if (est_.initialized()) {
    est_.update(m, R);
  } else {
    est_.initialize(t, m, R);
  }
  ++stats_.bearings_fused;
}

bool LandingController::bearingFresh(double now) const {
  return t_bearing_accepted_ && now - *t_bearing_accepted_ <= c_.fsm.bearing_lost_s;
}

TickOutput LandingController::tick(double now) {
  TickOutput out;
  const auto v_now = vel_.latest();
  const auto q_now = att_.latest();

  landing_core::FsmInputs in;
  in.t = now;
  in.armed = armed_;
  in.offboard_active = offboard_;
  in.landed = landed_;
  in.sixdof_trusted = gate_.sixdofTrusted(now);
  in.bearing_fresh = bearingFresh(now);
  bool valid = est_.initialized() && v_now.has_value() && q_now.has_value();
  Eigen::Vector3d r = Eigen::Vector3d::Zero(), v_pad = Eigen::Vector3d::Zero();
  if (valid) {
    // Read-only extrapolation to "now"; the filter itself stays at its own time.
    v_pad = est_.vPad();
    r = est_.r() + (v_pad - *v_now) * (now - est_.time());
    valid = r.allFinite() && v_pad.allFinite();
  }
  in.estimate_valid = valid;
  in.estimate_age_s = est_.initialized() ? now - est_.lastUpdateTime() : 1e9;
  in.r_N = valid ? r : Eigen::Vector3d::Zero();
  in.v_pad_N = valid ? v_pad : Eigen::Vector3d::Zero();
  in.v_drone_N = v_now ? *v_now : Eigen::Vector3d::Zero();
  in.h_sensor = valid ? landing_core::sensorHeightAbovePad(r, c_.mount, *q_now) : 0.0;

  const State before = fsm_.state();
  const Command cmd = fsm_.step(in);
  const State after = fsm_.state();
  out.cmd = cmd;
  out.state = after;
  out.state_changed = after != before;
  out.r_valid = valid;
  out.r_N = in.r_N;

  // Engagement (IDLE -> SEARCH): keep the pad estimate only if it is fresh (process.md §8).
  if (after == State::SEARCH && before != State::SEARCH) {
    const bool stale = !est_.initialized() || now - est_.lastUpdateTime() > c_.fsm.estimate_fresh_s;
    if (stale) {
      if (est_.initialized()) ++stats_.estimator_resets;
      est_ = landing_core::PadEstimator(c_.estimator);
      gate_.reset();
    }
  }

  // Setpoint. A non-finite velocity command falls back to a position hold.
  const bool velocity = cmd.kind == Command::Kind::Velocity && cmd.v_N.allFinite();
  if (lp_last_ && lp_last_->xy_valid && lp_last_->z_valid) {
    if (!have_hold_ || !offboard_) {  // not in Offboard: follow the drone, ready to engage
      hold_N_ = lp_last_->p_N;
      yaw_ = lp_last_->heading;
      have_hold_ = true;
    } else if (!velocity && last_was_velocity_) {  // velocity control ended: hold here
      hold_N_ = lp_last_->p_N;
    }
  }
  last_was_velocity_ = velocity;
  out.velocity = velocity;
  out.velocity_N = velocity ? cmd.v_N : Eigen::Vector3d::Zero();
  out.hold_N = hold_N_;
  out.yaw = yaw_;
  out.hold_valid = have_hold_;

  // PX4 commands: SetModeHold comes once from the FSM; Disarm repeats every step in
  // TOUCHDOWN, so it is sent at most every command_repeat_s.
  if (cmd.kind == Command::Kind::SetModeHold || cmd.kind == Command::Kind::Disarm) {
    const bool due = !t_last_vehicle_cmd_ || last_vehicle_cmd_ != cmd.kind ||
                     now - *t_last_vehicle_cmd_ >= c_.command_repeat_s - 1e-9;
    if (due) {
      out.vehicle_command = cmd.kind;
      t_last_vehicle_cmd_ = now;
      last_vehicle_cmd_ = cmd.kind;
    }
  }
  return out;
}

}  // namespace landing_offboard
