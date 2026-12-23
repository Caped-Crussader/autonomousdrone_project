// landing_controller.cpp — see landing_controller.hpp (plan Task 10).
#include "landing_controller.hpp"

#include <algorithm>
#include <cmath>

namespace landing_offboard {

using landing_core::ApproachState;
using landing_core::Command;
using landing_core::State;
using landing_core::Verdict;

namespace {
constexpr double kSameTime_s = 0.1;  // messages this close together were lost together

landing_core::ApproachConfig approachConfig(const ControllerConfig& c) {
  landing_core::ApproachConfig a = c.approach;
  a.command_repeat_s = c.command_repeat_s;
  return a;
}
}  // namespace

LandingController::LandingController(ControllerConfig c)
    : c_(std::move(c)),
      gate_(c_.gate),
      est_(c_.estimator),
      fsm_(c_.fsm),
      approach_(approachConfig(c_)),
      att_(c_.buffer_span_s),
      pos_(c_.buffer_span_s),
      vel_(c_.buffer_span_s),
      disp_(c_.buffer_span_s) {}

void LandingController::checkClock(double now) {
  if (t_last_call_ && now < *t_last_call_ - c_.clock_back_tolerance_s) {
    // Start over, but keep PX4's last known mode (it is re-sent within 0.2 s anyway), the
    // statistics, and the states last reported, so that leaving them is still announced.
    LandingController fresh(c_);
    fresh.armed_ = armed_;
    fresh.offboard_ = offboard_;
    fresh.landed_ = landed_;
    fresh.stats_ = stats_;
    ++fresh.stats_.clock_resets;
    fresh.state_reported_ = state_reported_;
    fresh.approach_reported_ = approach_reported_;
    *this = fresh;
  }
  t_last_call_ = t_last_call_ ? std::max(*t_last_call_, now) : now;
}

void LandingController::onAttitude(double t, const Eigen::Quaterniond& q_NB) {
  if (!std::isfinite(t) || !q_NB.coeffs().allFinite() || q_NB.norm() < 1e-6) return;
  checkClock(t);
  att_.push(t, q_NB.normalized());
}

void LandingController::onLocalPosition(double t, const LocalPosition& lp) {
  // A message with any non-finite value is dropped whole: nothing downstream sees NaN.
  if (!std::isfinite(t) || !lp.p_N.allFinite() || !lp.v_N.allFinite() || !std::isfinite(lp.heading) ||
      !lp.delta_xy.allFinite() || !std::isfinite(lp.delta_z) || !std::isfinite(lp.delta_heading))
    return;
  checkClock(t);
  if (lp_last_) {
    if (lp.vxy_reset_counter != lp_last_->vxy_reset_counter || lp.vz_reset_counter != lp_last_->vz_reset_counter) {
      if (est_.initialized()) est_.inflateVelocity();  // EKF velocity reset (process.md §7)
    }
    // Position and heading resets: the frame jumped, not the drone. Move what is latched in
    // the old frame. (PX4 does this only for the last setpoint it received.)
    const bool xy = lp.xy_reset_counter != lp_last_->xy_reset_counter;
    const bool z = lp.z_reset_counter != lp_last_->z_reset_counter;
    if (xy) hold_N_.head<2>() += lp.delta_xy;
    if (z) {
      hold_N_.z() += lp.delta_z;
      if (pad_z_N_) *pad_z_N_ += lp.delta_z;
      if (home_z_N_) *home_z_N_ += lp.delta_z;
    }
    if (xy || z) pos_.clear();  // do not interpolate across the jump
    if (lp.heading_reset_counter != lp_last_->heading_reset_counter)
      yaw_ = std::remainder(yaw_ + lp.delta_heading, 2.0 * M_PI);
  }
  if (lp.xy_valid && lp.z_valid) pos_.push(t, lp.p_N);
  if (lp.v_xy_valid && lp.v_z_valid) {
    if (const auto t_prev = vel_.latestTime(); t_prev && t > *t_prev)
      disp_sum_ += 0.5 * (*vel_.latest() + lp.v_N) * (t - *t_prev);
    vel_.push(t, lp.v_N);
    disp_.push(t, disp_sum_);
  }
  lp_last_ = lp;
  t_lpos_ = t;
}

std::optional<Eigen::Vector3d> LandingController::displacementAt(double t) const {
  const auto t_new = disp_.latestTime();
  if (!t_new) return std::nullopt;
  if (t > *t_new) return Eigen::Vector3d(*disp_.latest() + *vel_.latest() * (t - *t_new));
  return disp_.at(t);
}

void LandingController::advance(landing_core::PadEstimator& est, Eigen::Vector3d& disp_at_est, double t) const {
  const double dt = t - est.time();
  const auto d = displacementAt(t);
  if (!(dt > 0.0) || !d) return;  // predict() would be a no-op, too
  est.predict(t, (*d - disp_at_est) / dt);
  disp_at_est = *d;
}

std::optional<double> LandingController::padAltitude() const {
  if (pad_z_N_) return pad_z_N_;
  if (!c_.pad_altitude_from_home) return c_.pad_below_home_m;
  if (home_z_N_) return *home_z_N_ + c_.pad_below_home_m;
  return std::nullopt;
}

void LandingController::onVehicleStatus(bool armed, bool offboard_active, bool hold_active) {
  if (armed && !armed_) {  // a new flight: PX4 sets home here, and the height datum may have drifted
    pad_z_N_.reset();
    R_NM_.reset();
    home_z_N_.reset();
    if (landed_ && lp_last_ && lp_last_->z_valid) home_z_N_ = lp_last_->p_N.z();
  }
  armed_ = armed;
  offboard_ = offboard_active;
  hold_ = hold_active;
  t_status_ = t_last_call_;  // at most one tick (20 ms) ago
}

void LandingController::onLandDetected(bool landed) { landed_ = landed; }

void LandingController::onPx4Target(const landing_core::GlobalPoint& target) { px4_target_ = target; }

void LandingController::onPose(double now, const landing_core::PoseSample& s) {
  checkClock(now);
  ++stats_.poses;
  const double t = s.t - c_.sensor_latency_s;
  const auto q = att_.at(t);
  if (!q || !vel_.at(t)) {
    ++stats_.poses_no_pixhawk_data;
    return;
  }
  landing_core::PoseSample ss = s;
  ss.t = t;
  const Eigen::Vector3d z = landing_core::padRelNed(ss, c_.mount, *q);
  const Eigen::Matrix3d R = landing_core::covPosNed(ss, c_.mount, *q, c_.estimator.meas_floor_m);
  std::optional<double> maha;
  if (est_.initialized()) {
    advance(est_, disp_est_, t);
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
    disp_est_ = *displacementAt(t);
  }
  // For the bearing path: pad altitude (NED z of the pad top) and pad orientation.
  if (const auto p = pos_.at(t)) pad_z_N_ = p->z() + z.z();
  R_NM_ = q->toRotationMatrix() * c_.mount.R_BS * ss.q_MS.normalized().toRotationMatrix().transpose();
}

void LandingController::onBearing(double now, const landing_core::BearingSample& b) {
  if (b.id != c_.bearing_id) return;
  checkClock(now);
  ++stats_.bearings;
  const double t = b.t - c_.sensor_latency_s;
  if (t_bearing_eval_ && t - *t_bearing_eval_ < c_.bearing_min_interval_s) return;

  const auto q = att_.at(t);
  const auto p = pos_.at(t);
  const auto pad_z = padAltitude();
  if (now - t > c_.gate.stale_s || !q || !p || !vel_.at(t) || !pad_z || !std::isfinite(b.x_angle) ||
      !std::isfinite(b.z_angle)) {
    ++stats_.bearings_rejected;
    return;  // the slot stays free: the next frame may already have its PX4 data
  }
  t_bearing_eval_ = t;
  // Ray from the sensor, cut at the depth of the beacon below the sensor.
  const Eigen::Vector3d ray = landing_core::bearingRayNed(b, c_.mount, *q);
  const Eigen::Vector3d s_N = *q * c_.mount.t_BS;  // sensor minus body
  const double h_sensor = *pad_z - p->z() - s_N.z();  // sensor height above the pad top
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
    Eigen::Vector3d disp_probe = disp_est_;
    advance(probe, disp_probe, t);
    if (!(probe.mahalanobisSq(m, R) <= c_.gate.chi2_gate)) {
      ++stats_.bearings_rejected;
      return;
    }
    if (fuse) {
      est_ = probe;
      disp_est_ = disp_probe;
    }
  }
  ++stats_.bearings_accepted;
  t_bearing_accepted_ = t;
  if (!fuse) return;
  if (est_.initialized()) {
    est_.update(m, R);
  } else {
    est_.initialize(t, m, R);
    disp_est_ = *displacementAt(t);
  }
  ++stats_.bearings_fused;
}

bool LandingController::bearingFresh(double now) const {
  return t_bearing_accepted_ && now - *t_bearing_accepted_ <= c_.bearing_fresh_s;
}

landing_core::ApproachInputs LandingController::approachInputs(double now) const {
  auto recent = [&](const std::optional<double>& t) { return t && now - *t <= c_.px4_stale_s; };
  landing_core::ApproachInputs in;
  in.t = now;
  in.armed = armed_;
  in.landed = landed_;
  // If the position is too old, the link may be gone, and with it the news that the pilot flies now.
  // "Hold" then only counts if it came clearly later than the last position.
  const bool link_ok = recent(t_lpos_) || (t_lpos_ && t_status_ && *t_status_ > *t_lpos_ + kSameTime_s);
  in.hold_active = hold_ && recent(t_status_) && link_ok;
  in.offboard_active = offboard_;
  in.pad_z_N = padAltitude();
  in.px4_target = px4_target_;
  if (lp_last_) {
    const LocalPosition& lp = *lp_last_;
    in.position_ok = lp.xy_valid && lp.z_valid && lp.v_xy_valid && lp.xy_global && lp.z_global &&
                     !lp.dead_reckoning && recent(t_lpos_);
    in.eph_m = lp.eph_m;
    in.ref_lat_deg = lp.ref_lat_deg;
    in.ref_lon_deg = lp.ref_lon_deg;
    in.ref_alt_m = lp.ref_alt_m;
    in.p_N = lp.p_N;
    in.v_N = lp.v_N;
  }
  return in;
}

std::string LandingController::startApproach(double now) {
  checkClock(now);
  const std::string refused = approach_.start(approachInputs(now));
  if (refused.empty()) approach_started_ = true;
  return refused;
}

void LandingController::tickApproach(double now, TickOutput& out) {
  out.approach_command = approach_.step(approachInputs(now));
  out.approach_state = approach_.state();
  // An approach that was started and ended between two reports is news, too.
  out.approach_changed = out.approach_state != approach_reported_ || approach_started_;
  approach_reported_ = out.approach_state;
  approach_started_ = false;
  out.approach_reason = approach_.reason();
  if (out.approach_changed && out.approach_state == ApproachState::OFF && out.approach_reason.empty())
    out.approach_reason = "the clock was reset";  // checkClock() started over
}

TickOutput LandingController::tick(double now) {
  checkClock(now);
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
  const auto disp_now = displacementAt(now);
  bool valid = est_.initialized() && v_now && q_now && disp_now;
  Eigen::Vector3d r = Eigen::Vector3d::Zero(), v_pad = Eigen::Vector3d::Zero();
  if (valid) {
    // Read-only extrapolation to "now"; the filter itself stays at its own time.
    v_pad = est_.vPad();
    r = est_.r() + v_pad * (now - est_.time()) - (*disp_now - disp_est_);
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
  out.state_changed = after != state_reported_;  // not `before`: a clock reset changes it, too
  state_reported_ = after;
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

  // Setpoint. TOUCHDOWN keeps pushing down at the commit rate; a non-finite velocity command
  // falls back to a hold.
  const bool engaged = armed_ && offboard_;
  Eigen::Vector3d v_cmd = cmd.v_N;
  if (cmd.kind == Command::Kind::Disarm) v_cmd = Eigen::Vector3d(0.0, 0.0, c_.fsm.commit_descent_m_s);
  bool velocity = (cmd.kind == Command::Kind::Velocity || cmd.kind == Command::Kind::Disarm) && v_cmd.allFinite();
  if (velocity) relatch_hold_ = true;
  if (lp_last_ && lp_last_->xy_valid && lp_last_->z_valid) {
    if (!have_hold_ || !engaged) {  // PX4 is not flying our setpoints: follow the drone
      hold_N_ = lp_last_->p_N;
      yaw_ = lp_last_->heading;
      have_hold_ = true;
      relatch_hold_ = velocity;
    } else if (!velocity && relatch_hold_) {  // velocity control ended: hold here
      hold_N_ = lp_last_->p_N;
      relatch_hold_ = false;
    }
  }
  if (!velocity && relatch_hold_) {  // no valid position to hold yet: stop, do not go back
    velocity = true;
    v_cmd.setZero();
  }
  out.velocity = velocity;
  out.velocity_N = velocity ? v_cmd : Eigen::Vector3d::Zero();
  out.hold_N = hold_N_;
  out.yaw = yaw_;
  out.hold_valid = have_hold_;

  // PX4 commands, repeated until they have taken effect (/fmu/in is best effort). The FSM asks
  // for SetModeHold once, on leaving EXIT, and for Disarm on every step in TOUCHDOWN.
  if (cmd.kind == Command::Kind::SetModeHold) hold_requested_ = true;
  if (!engaged) hold_requested_ = false;
  std::optional<Command::Kind> wanted;
  if (cmd.kind == Command::Kind::Disarm) {
    wanted = Command::Kind::Disarm;
  } else if (hold_requested_) {
    wanted = Command::Kind::SetModeHold;
  }
  if (wanted && (!t_last_vehicle_cmd_ || last_vehicle_cmd_ != wanted ||
                 now - *t_last_vehicle_cmd_ >= c_.command_repeat_s - 1e-9)) {
    out.vehicle_command = wanted;
    t_last_vehicle_cmd_ = now;
    last_vehicle_cmd_ = wanted;
  }
  tickApproach(now, out);
  return out;
}

}  // namespace landing_offboard
