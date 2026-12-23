// landing_core/approach.hpp — the flight to the pad before the landing
// (docs/superpowers/specs/2026-12-23-gps-approach-design.md).
//
// PX4 flies: ApproachManager only decides which command to send, and when. On a start command it
// sends PX4 the pad's GPS position once (FlyTo), watches the distance, and asks for Offboard on
// arrival. From there LandingFsm takes over, which knows nothing about the approach.
//
// Rules that keep the pilot in charge:
//  - Commands are sent only while PX4 is in Hold: each of them changes PX4's mode, so a late one
//    would take control away from a pilot who has just taken over.
//  - FlyTo is sent once, and once more only if the drone has not moved at all.
//  - Pause and "Go to location" in QGC leave PX4 in Hold, but give it another target. PX4 reports
//    its target: once that is no longer ours, somebody else is flying. Say so, send nothing.
//  - If that report got lost: a drone that stops on the way was stopped by somebody, too. And
//    without any report of our target, the approach ends above the pad, in Hold.
//  - After any end, only a new start command starts it again.
//
// Positions and velocities are PX4's local NED; z points down.
#pragma once

#include <optional>
#include <string>

#include <Eigen/Core>

namespace landing_core {

// Metres north and east of the reference point. Same earth radius as PX4: 6371000 m.
Eigen::Vector2d latLonToNorthEast(double lat_deg, double lon_deg, double ref_lat_deg, double ref_lon_deg);

enum class ApproachState { OFF, FLY_TO_PAD, HANDOVER };
const char* toString(ApproachState s);

struct ApproachConfig {
  double pad_lat_deg = 0.0, pad_lon_deg = 0.0;  // both 0: not set, every start is refused
  double approach_height_m = 10.0;              // height above the pad on arrival
  double approach_speed_m_s = 3.0;              // sideways speed limit
  double approach_max_distance_m = 100.0;       // start checks: the pad may be this far away,
  double approach_min_height_m = 5.0;           //   the drone must be this high above it,
  double approach_eph_max_m = 3.0;              //   and PX4's position error at most this (also on the way)
  double arrival_radius_m = 1.0;                // arrived: all three, for arrival_hold_s without a break
  double arrival_height_tol_m = 1.0;
  double arrival_speed_m_s = 0.5;
  double arrival_hold_s = 1.0;
  double progress_min_m = 1.0;                  // "coming closer": this much within progress_timeout_s
  double progress_timeout_s = 5.0;
  double approach_timeout_s = 90.0;
  double handover_timeout_s = 5.0;
  double command_repeat_s = 0.5;                // Offboard requests
  bool approach_auto_offboard = true;           // false: end on arrival, in Hold
};

// A point as PX4 takes and reports it: degrees, and metres above sea level in single precision.
// PX4 passes the numbers on unchanged, so == tells whether a target is ours.
struct GlobalPoint {
  double lat_deg = 0.0, lon_deg = 0.0;
  float alt_amsl_m = 0.0f;
  bool operator==(const GlobalPoint& o) const {
    return lat_deg == o.lat_deg && lon_deg == o.lon_deg && alt_amsl_m == o.alt_amsl_m;
  }
};

struct ApproachInputs {
  double t = 0.0;
  bool armed = false, landed = false, offboard_active = false;
  bool hold_active = false;  // in Hold because somebody chose it, not because of a failsafe
  bool position_ok = false;  // valid, global, not dead-reckoning, fresh
  double eph_m = 0.0, ref_lat_deg = 0.0, ref_lon_deg = 0.0, ref_alt_m = 0.0;
  Eigen::Vector3d p_N = Eigen::Vector3d::Zero(), v_N = Eigen::Vector3d::Zero();
  std::optional<double> pad_z_N;  // local z of the pad top; nullopt: unknown
  std::optional<GlobalPoint> px4_target;  // where PX4 last said it is flying to; nullopt: unknown
};

struct ApproachCommand {
  enum class Kind { FlyTo, Stop, RequestOffboard } kind = Kind::Stop;
  double lat_deg = 0.0, lon_deg = 0.0, alt_amsl_m = 0.0, speed_m_s = 0.0;  // FlyTo only
};

class ApproachManager {
 public:
  explicit ApproachManager(ApproachConfig c);

  // "" = started, else the reason for refusing. Sends nothing itself: the next step() does.
  std::string start(const ApproachInputs& in);
  // Every tick; returns the command to send now.
  std::optional<ApproachCommand> step(const ApproachInputs& in);

  ApproachState state() const { return state_; }
  const std::string& reason() const { return reason_; }  // why it last ended; "" while running

 private:
  std::optional<ApproachCommand> stepFlyToPad(const ApproachInputs& in);
  std::optional<ApproachCommand> stepHandover(const ApproachInputs& in);
  bool gpsGood(const ApproachInputs& in) const;
  Eigen::Vector3d target(const ApproachInputs& in) const;  // local NED; needs pad_z_N
  ApproachCommand flyTo(const ApproachInputs& in);
  bool hasAnotherTarget(const ApproachInputs& in);  // PX4 is flying to somebody else's
  std::optional<ApproachCommand> end(const std::string& reason);         // silently
  std::optional<ApproachCommand> stopAndEnd(const std::string& reason);  // stop the drone first

  ApproachConfig c_;
  ApproachState state_ = ApproachState::OFF;
  std::string reason_;
  double t_start_ = 0.0;
  int targets_sent_ = 0;
  GlobalPoint sent_;                       // our target
  std::optional<GlobalPoint> before_;      // PX4's when we sent ours
  bool accepted_ = false;                  // PX4 has reported ours
  bool moved_ = false;                     // the drone was on its way
  double closest_m_ = 0.0;                 // distance at the last progress
  double t_progress_ = 0.0;
  std::optional<double> t_arrived_;        // inside the arrival limits since
  double t_handover_ = 0.0;
  std::optional<double> t_request_;        // last Offboard request
};

}  // namespace landing_core
