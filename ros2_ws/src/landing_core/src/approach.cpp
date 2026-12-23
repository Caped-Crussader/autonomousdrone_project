// approach.cpp — see landing_core/approach.hpp.
#include "landing_core/approach.hpp"

#include <cmath>
#include <cstdio>

namespace landing_core {

namespace {
constexpr double kEarthRadius_m = 6371000.0;  // PX4's CONSTANTS_RADIUS_OF_EARTH
constexpr double kEps = 1e-9;                 // time comparisons at 50 Hz must not miss a tick
constexpr char kNotInHoldAnyMore[] = "PX4 is not in Hold any more, or in a failsafe";
constexpr char kAnotherTarget[] = "PX4 was given another target";

std::string metres(double v) {
  char s[32];
  std::snprintf(s, sizeof(s), "%.1f m", v);
  return s;
}
}  // namespace

Eigen::Vector2d latLonToNorthEast(double lat_deg, double lon_deg, double ref_lat_deg, double ref_lon_deg) {
  constexpr double rad = M_PI / 180.0;
  return {(lat_deg - ref_lat_deg) * rad * kEarthRadius_m,
          (lon_deg - ref_lon_deg) * rad * kEarthRadius_m * std::cos(ref_lat_deg * rad)};
}

const char* toString(ApproachState s) {
  switch (s) {
    case ApproachState::OFF: return "OFF";
    case ApproachState::FLY_TO_PAD: return "FLY_TO_PAD";
    case ApproachState::HANDOVER: return "HANDOVER";
  }
  return "?";
}

ApproachManager::ApproachManager(ApproachConfig c) : c_(c) {}

bool ApproachManager::gpsGood(const ApproachInputs& in) const {
  return in.position_ok && in.eph_m <= c_.approach_eph_max_m;  // false for NaN
}

Eigen::Vector3d ApproachManager::target(const ApproachInputs& in) const {
  const Eigen::Vector2d ne = latLonToNorthEast(c_.pad_lat_deg, c_.pad_lon_deg, in.ref_lat_deg, in.ref_lon_deg);
  return {ne.x(), ne.y(), *in.pad_z_N - c_.approach_height_m};
}

ApproachCommand ApproachManager::flyTo(const ApproachInputs& in) {
  ApproachCommand cmd;
  cmd.kind = ApproachCommand::Kind::FlyTo;
  cmd.lat_deg = c_.pad_lat_deg;
  cmd.lon_deg = c_.pad_lon_deg;
  cmd.alt_amsl_m = in.ref_alt_m - *in.pad_z_N + c_.approach_height_m;
  cmd.speed_m_s = c_.approach_speed_m_s;
  ++targets_sent_;
  sent_ = {cmd.lat_deg, cmd.lon_deg, static_cast<float>(cmd.alt_amsl_m)};
  before_ = in.px4_target;
  accepted_ = false;
  return cmd;
}

bool ApproachManager::hasAnotherTarget(const ApproachInputs& in) {
  if (targets_sent_ == 0 || !in.px4_target) return false;
  if (*in.px4_target == sent_) {
    accepted_ = true;
    return false;
  }
  // Still the old one: ours is on its way, or the geofence has refused it.
  return accepted_ || !(before_ && *in.px4_target == *before_);
}

std::optional<ApproachCommand> ApproachManager::end(const std::string& reason) {
  state_ = ApproachState::OFF;
  reason_ = reason;
  return std::nullopt;
}

std::optional<ApproachCommand> ApproachManager::stopAndEnd(const std::string& reason) {
  end(reason);
  ApproachCommand cmd;
  cmd.kind = ApproachCommand::Kind::Stop;
  return cmd;
}

std::string ApproachManager::start(const ApproachInputs& in) {
  if (state_ != ApproachState::OFF) return "the approach is already running";
  if (!in.armed) return "the drone is not armed";
  if (in.landed) return "the drone is on the ground";
  if (!in.hold_active) return "PX4 is not in Hold, or in a failsafe";
  if (c_.pad_lat_deg == 0.0 && c_.pad_lon_deg == 0.0) return "pad_lat_deg and pad_lon_deg are not set";
  if (!in.position_ok) return "no good GPS position";
  if (!gpsGood(in)) return "GPS is off by up to " + metres(in.eph_m) + ", more than " + metres(c_.approach_eph_max_m);
  if (!in.pad_z_N) return "the pad's altitude is unknown";
  // Written as !(x <= max), so that NaN is refused, too.
  const double away = (target(in) - in.p_N).head<2>().norm();
  if (!(away <= c_.approach_max_distance_m))
    return "the pad is " + metres(away) + " away, more than " + metres(c_.approach_max_distance_m) +
           ": check pad_lat_deg and pad_lon_deg";
  const double height = *in.pad_z_N - in.p_N.z();
  if (!(height >= c_.approach_min_height_m))
    return "the drone is only " + metres(height) + " above the pad, less than " + metres(c_.approach_min_height_m);

  *this = ApproachManager(c_);  // nothing is left of an earlier approach
  state_ = ApproachState::FLY_TO_PAD;
  t_start_ = in.t;
  return "";
}

std::optional<ApproachCommand> ApproachManager::step(const ApproachInputs& in) {
  switch (state_) {
    case ApproachState::OFF: return std::nullopt;
    case ApproachState::FLY_TO_PAD: return stepFlyToPad(in);
    case ApproachState::HANDOVER: return stepHandover(in);
  }
  return std::nullopt;
}

std::optional<ApproachCommand> ApproachManager::stepFlyToPad(const ApproachInputs& in) {
  // First of all, before anything that can send a command: is it still ours to command?
  if (!in.armed) return end("the drone was disarmed");
  if (!in.hold_active) return end(kNotInHoldAnyMore);
  if (hasAnotherTarget(in)) return end(kAnotherTarget);

  if (in.t - t_start_ >= c_.approach_timeout_s - kEps) return stopAndEnd("timeout");
  if (!gpsGood(in)) return stopAndEnd("no good GPS position any more");
  if (!in.pad_z_N) return stopAndEnd("the pad's altitude is unknown");

  const Eigen::Vector3d to_go = target(in) - in.p_N;
  if (targets_sent_ == 0) {
    closest_m_ = to_go.norm();
    t_progress_ = in.t;
    return flyTo(in);
  }

  if (in.v_N.norm() > c_.arrival_speed_m_s) moved_ = true;

  const bool there = to_go.head<2>().norm() <= c_.arrival_radius_m && std::abs(to_go.z()) <= c_.arrival_height_tol_m;
  if (there && in.v_N.norm() < c_.arrival_speed_m_s) {
    if (!t_arrived_) t_arrived_ = in.t;
    if (in.t - *t_arrived_ >= c_.arrival_hold_s - kEps) {
      if (!c_.approach_auto_offboard) return end("arrived, staying in Hold");
      // Without its report we would not see that somebody has pressed Pause here.
      if (!accepted_) return end("PX4 did not confirm our target, staying in Hold");
      state_ = ApproachState::HANDOVER;
      t_handover_ = in.t;
    }
  } else {
    t_arrived_.reset();
  }

  if (there) {  // waiting here is not a lack of progress
    t_progress_ = in.t;
  } else if (to_go.norm() <= closest_m_ - c_.progress_min_m) {
    closest_m_ = to_go.norm();
    t_progress_ = in.t;
    moved_ = true;
  } else if (in.t - t_progress_ >= c_.progress_timeout_s - kEps) {
    if (moved_) return end("the drone was stopped on the way");
    if (targets_sent_ >= 2) return stopAndEnd("PX4 does not fly to the pad: is it outside the geofence?");
    t_progress_ = in.t;
    return flyTo(in);
  }
  return std::nullopt;
}

std::optional<ApproachCommand> ApproachManager::stepHandover(const ApproachInputs& in) {
  if (in.offboard_active) return end("handed over to Offboard");
  if (!in.armed) return end("the drone was disarmed");
  if (!in.hold_active) return end(kNotInHoldAnyMore);
  if (hasAnotherTarget(in)) return end(kAnotherTarget);
  if (in.t - t_handover_ >= c_.handover_timeout_s - kEps) return end("PX4 did not accept Offboard");
  if (t_request_ && in.t - *t_request_ < c_.command_repeat_s - kEps) return std::nullopt;
  t_request_ = in.t;
  ApproachCommand cmd;
  cmd.kind = ApproachCommand::Kind::RequestOffboard;
  return cmd;
}

}  // namespace landing_core
