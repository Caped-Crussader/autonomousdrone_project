// kipa_sim/fake_kipa_core.hpp — the ROS-free core of fake_kipa_node (plan Task 9).
//
// Gazebo publishes the drone's odometry at ~250 Hz (sim time); the real sensor runs at
// 380 Hz. ROS timers under sim time cannot fire faster than /clock, so frames are generated
// inside the odometry callback: on each drone odometry sample at t_k, every sensor frame on
// the 1/380 s grid with time in (t_{k-1}, t_k] is produced. Frame f (stamp t_f) shows the
// truth at t_f - latency_s, interpolated (lerp / slerp) in a short pose history. That puts
// the one-frame latency of the real sensor into the stamps.
//
// Odometry is the model frame's ABSOLUTE world pose (Task 8 finding, not spawn-relative):
//   T_W_body = T_W_model * Translation(base_link_in_model)   (x500: base_link 0.24 m above)
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "kipa_sim/sensor_model.hpp"

namespace kipa_sim {

// Body (base_link, FLU) world pose from a model-frame odometry pose. The offset is in the
// model frame's axes, so it tilts with the airframe.
Eigen::Isometry3d bodyFromModelOdom(const Eigen::Isometry3d& T_W_model, const Eigen::Vector3d& base_link_in_model);

// The vendor mount R_BS = [[0,0,1],[1,0,0],[0,1,0]] (sensor -> body FRD). Same matrix as
// landing_core::vendorR_BS(); test_roundtrip checks that the two agree.
Eigen::Matrix3d vendorMount();

// Short history of stamped poses.
//   push(): stamps must increase; an equal stamp replaces the newest pose, an older one is
//           ignored. Keeps the newest `capacity` poses.
//   at(t):  lerp (position) / slerp (rotation) between the two poses around t; clamped to
//           the oldest / newest pose outside the stored span; nullopt if empty.
class PoseHistory {
 public:
  explicit PoseHistory(std::size_t capacity = 8);
  void push(double t, const Eigen::Isometry3d& T);
  std::optional<Eigen::Isometry3d> at(double t) const;
  std::optional<double> newestTime() const;
  void clear();

 private:
  std::size_t capacity_;
  std::deque<std::pair<double, Eigen::Isometry3d>> buf_;
};

// The sensor frame grid: frame n has time n / rate_hz.
//   advance(t) returns the frame times in (t_prev, t], oldest first, but at most
//   max_frames (the newest ones; a long gap in odometry is not filled in).
//   The first call, and any call with t < t_prev (world reset), returns nothing and
//   restarts the grid at t.
class FrameClock {
 public:
  FrameClock(double rate_hz, int max_frames);
  std::vector<double> advance(double t);

 private:
  double rate_hz_;
  int max_frames_;
  std::optional<double> t_prev_;
  long long n_last_ = 0;  // index of the newest frame already emitted (or skipped)
};

// Height-triggered fault injections: a flat list [trigger_h_m, kind, duration_s, ...].
// Each entry fires once: the first time the sensor height above the pad goes below
// trigger_h_m after it has been at or above it (so a drone starting on the pad fires on
// its way down, not at take-off).
struct ScheduledFault {
  double trigger_h_m = 0.0;
  uint8_t kind = 0;  // kFaultDegrade / kFaultDropout
  double duration_s = 0.0;
};

class FaultSchedule {
 public:
  // Throws std::invalid_argument if the list is not a multiple of 3 long, a kind is not
  // DEGRADE (1) or DROPOUT (2), a trigger height is not > 0, or a DROPOUT has duration <= 0.
  explicit FaultSchedule(const std::vector<double>& flat = {});
  // Entries that fire at this height (in list order).
  std::vector<ScheduledFault> update(double h_sensor_m);
  std::size_t size() const { return entries_.size(); }

 private:
  struct Entry {
    ScheduledFault f;
    bool armed = false;
    bool fired = false;
  };
  std::vector<Entry> entries_;
};

struct FakeKipaConfig {
  SensorModelConfig sensor;
  Eigen::Vector3d base_link_in_model = Eigen::Vector3d(0, 0, 0.24);
  Eigen::Matrix3d R_BS = vendorMount();
  Eigen::Vector3d t_BS = Eigen::Vector3d(0, 0, 0.127);  // sensor in body FRD [m]
  // Static pad: the world pose of the pad's link frame (for kipa_pad, pad_link = model frame).
  Eigen::Isometry3d T_W_pad = Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.04));
  bool pad_moving = false;  // true: use onPadOdom() poses instead of T_W_pad
  std::vector<double> fault_schedule;
  int max_frames_per_odom = 38;  // 0.1 s of frames at most per odometry sample
};

struct FaultEvent {
  ScheduledFault fault;
  double t = 0.0;         // frame stamp at which it fired
  double h_sensor_m = 0.0;
  bool accepted = false;  // SensorModel::injectFault() result
};

class FakeKipa {
 public:
  struct Output {
    std::vector<Frame> frames;
    std::vector<FaultEvent> faults;
  };

  explicit FakeKipa(FakeKipaConfig c);
  // One drone odometry sample (sim time, model-frame world pose). Returns the frames whose
  // stamps fall in (previous sample, t]. With pad_moving and no pad pose yet: no frames.
  // If t goes backwards (world reset) everything starts over: histories, sensor model
  // (same seed, seq from 1) and fault schedule.
  Output onDroneOdom(double t, const Eigen::Isometry3d& T_W_model);
  // Moving pad: one pad odometry sample (world pose of the pad link frame).
  void onPadOdom(double t, const Eigen::Isometry3d& T_W_padlink);
  // The InjectFault service: forwards to SensorModel::injectFault().
  bool injectFault(uint8_t kind, double duration_s, double jump_m);
  bool faultActive() const;
  const FakeKipaConfig& config() const { return c_; }

 private:
  FakeKipaConfig c_;
  SensorModel model_;
  FaultSchedule schedule_;
  FrameClock clock_;
  PoseHistory drone_, pad_;
};

}  // namespace kipa_sim
