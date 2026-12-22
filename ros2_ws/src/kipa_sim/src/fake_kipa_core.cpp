// kipa_sim fake_kipa_core — see fake_kipa_core.hpp (plan Task 9).
#include "kipa_sim/fake_kipa_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace kipa_sim {

Eigen::Isometry3d bodyFromModelOdom(const Eigen::Isometry3d& T_W_model, const Eigen::Vector3d& base_link_in_model) {
  return T_W_model * Eigen::Translation3d(base_link_in_model);
}

Eigen::Matrix3d vendorMount() {
  Eigen::Matrix3d R;
  R << 0, 0, 1,
       1, 0, 0,
       0, 1, 0;
  return R;
}

// ---------------------------------------------------------------- PoseHistory

PoseHistory::PoseHistory(std::size_t capacity) : capacity_(capacity < 2 ? 2 : capacity) {}

void PoseHistory::push(double t, const Eigen::Isometry3d& T) {
  if (!buf_.empty()) {
    if (t < buf_.back().first) return;
    if (t == buf_.back().first) {
      buf_.back().second = T;
      return;
    }
  }
  buf_.emplace_back(t, T);
  while (buf_.size() > capacity_) buf_.pop_front();
}

std::optional<Eigen::Isometry3d> PoseHistory::at(double t) const {
  if (buf_.empty()) return std::nullopt;
  if (t <= buf_.front().first) return buf_.front().second;
  if (t >= buf_.back().first) return buf_.back().second;
  std::size_t hi = 1;
  while (buf_[hi].first < t) ++hi;  // buf_[hi-1].first < t <= buf_[hi].first
  const auto& [ta, A] = buf_[hi - 1];
  const auto& [tb, B] = buf_[hi];
  const double u = (t - ta) / (tb - ta);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = A.translation() + u * (B.translation() - A.translation());
  const Eigen::Quaterniond qa(A.linear()), qb(B.linear());
  T.linear() = qa.normalized().slerp(u, qb.normalized()).normalized().toRotationMatrix();
  return T;
}

std::optional<double> PoseHistory::newestTime() const {
  if (buf_.empty()) return std::nullopt;
  return buf_.back().first;
}

void PoseHistory::clear() { buf_.clear(); }

// ---------------------------------------------------------------- FrameClock

FrameClock::FrameClock(double rate_hz, int max_frames) : rate_hz_(rate_hz), max_frames_(max_frames < 1 ? 1 : max_frames) {
  if (!(rate_hz > 0.0)) throw std::invalid_argument("FrameClock: rate must be > 0");
}

std::vector<double> FrameClock::advance(double t) {
  // Index of the newest grid frame at or before t. The epsilon absorbs t * rate landing a
  // hair below an integer (e.g. 0.3 * 380 = 113.99999999999999).
  const long long n_hi = static_cast<long long>(std::floor(t * rate_hz_ + 1e-6));
  std::vector<double> out;
  if (!t_prev_ || t < *t_prev_) {  // first sample, or sim time went backwards (world reset)
    t_prev_ = t;
    n_last_ = n_hi;
    return out;
  }
  t_prev_ = t;
  const long long first = std::max(n_last_ + 1, n_hi - max_frames_ + 1);
  for (long long n = first; n <= n_hi; ++n) out.push_back(static_cast<double>(n) / rate_hz_);
  if (n_hi > n_last_) n_last_ = n_hi;
  return out;
}

// ---------------------------------------------------------------- FaultSchedule

FaultSchedule::FaultSchedule(const std::vector<double>& flat) {
  if (flat.size() % 3 != 0)
    throw std::invalid_argument("fault_schedule: expected [trigger_h_m, kind, duration_s] triples, got " +
                                std::to_string(flat.size()) + " numbers");
  for (std::size_t i = 0; i < flat.size(); i += 3) {
    ScheduledFault f;
    f.trigger_h_m = flat[i];
    f.duration_s = flat[i + 2];
    const double kind = flat[i + 1];
    if (!(f.trigger_h_m > 0.0)) throw std::invalid_argument("fault_schedule: trigger height must be > 0");
    if (kind == kFaultDegrade) {
      f.kind = kFaultDegrade;
    } else if (kind == kFaultDropout) {
      f.kind = kFaultDropout;
      if (!(f.duration_s > 0.0)) throw std::invalid_argument("fault_schedule: DROPOUT needs duration_s > 0");
    } else {
      throw std::invalid_argument("fault_schedule: kind must be 1 (DEGRADE) or 2 (DROPOUT)");
    }
    entries_.push_back(Entry{f});
  }
}

std::vector<ScheduledFault> FaultSchedule::update(double h) {
  std::vector<ScheduledFault> fired;
  for (Entry& e : entries_) {
    if (e.fired) continue;
    if (h >= e.f.trigger_h_m) {
      e.armed = true;
    } else if (e.armed) {
      e.fired = true;
      fired.push_back(e.f);
    }
  }
  return fired;
}

// ---------------------------------------------------------------- FakeKipa

namespace {
// Pose samples to keep so that t_f - latency_s stays inside the history: the latency at up to
// 1 kHz odometry, plus a few around it.
std::size_t historyCapacity(double latency_s) {
  return 8 + static_cast<std::size_t>(std::ceil(1000.0 * std::max(0.0, latency_s)));
}
}  // namespace

FakeKipa::FakeKipa(FakeKipaConfig c)
    : c_(std::move(c)),
      model_(c_.sensor),
      schedule_(c_.fault_schedule),
      clock_(c_.sensor.frame_rate_hz, c_.max_frames_per_odom),
      drone_(historyCapacity(c_.sensor.latency_s)),
      pad_(historyCapacity(c_.sensor.latency_s)) {}

FakeKipa::Output FakeKipa::onDroneOdom(double t, const Eigen::Isometry3d& T_W_model) {
  Output out;
  const auto newest = drone_.newestTime();
  if (newest && t < *newest) {  // world reset: old truth, episodes and fired faults are meaningless
    drone_.clear();
    pad_.clear();
    model_ = SensorModel(c_.sensor);
    schedule_ = FaultSchedule(c_.fault_schedule);
  }
  drone_.push(t, bodyFromModelOdom(T_W_model, c_.base_link_in_model));
  const std::vector<double> stamps = clock_.advance(t);
  if (c_.pad_moving && !pad_.newestTime()) return out;  // no pad pose yet

  for (const double t_f : stamps) {
    const double t_truth = t_f - c_.sensor.latency_s;
    const Eigen::Isometry3d T_W_body = *drone_.at(t_truth);
    const Eigen::Isometry3d T_W_pad = c_.pad_moving ? *pad_.at(t_truth) : c_.T_W_pad;
    Truth truth;
    truth.t = t_truth;
    truth.T_M_S = truthToSensorPose(T_W_body, T_W_pad, c_.R_BS, c_.t_BS);
    const double h_sensor = -truth.T_M_S.translation().y();  // y_M points into the pad
    for (const ScheduledFault& f : schedule_.update(h_sensor)) {
      FaultEvent e;
      e.fault = f;
      e.t = t_f;
      e.h_sensor_m = h_sensor;
      e.accepted = model_.injectFault(f.kind, f.duration_s, 0.0);
      out.faults.push_back(e);
    }
    Frame fr = model_.step(truth);
    fr.t = t_f;  // exactly on the grid (t_truth + latency can differ by an ulp)
    out.frames.push_back(std::move(fr));
  }
  return out;
}

void FakeKipa::onPadOdom(double t, const Eigen::Isometry3d& T_W_padlink) {
  const auto newest = pad_.newestTime();
  if (newest && t < *newest) pad_.clear();
  pad_.push(t, T_W_padlink);
}

bool FakeKipa::injectFault(uint8_t kind, double duration_s, double jump_m) {
  return model_.injectFault(kind, duration_s, jump_m);
}

bool FakeKipa::faultActive() const { return model_.faultActive(); }

}  // namespace kipa_sim
