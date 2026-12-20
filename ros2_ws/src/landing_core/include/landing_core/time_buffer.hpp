// landing_core/time_buffer.hpp — short history of stamped values with interpolation.
//
// PX4 /fmu/out timestamps use a different clock, so the wrapper stamps every message on
// receipt (ROS time) and stores it here; lookups happen at a sensor sample's stamp.
//
// Rules:
//   - push() expects non-decreasing stamps. An older stamp is dropped; an equal stamp
//     replaces the newest value.
//   - Samples older than (newest - span_s) are evicted (one is kept if it is the only one).
//   - at(t): nullopt if empty, t < oldest, or t > newest + kExtrapolate_s (0.02 s).
//     Between samples it interpolates (lerp for vectors/scalars, slerp for quaternions).
//     In (newest, newest + 0.02] it returns the newest value (no extrapolation).
#pragma once

#include <deque>
#include <optional>
#include <utility>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace landing_core {

// Interpolation between a (u = 0) and b (u = 1). Overloaded per value type.
inline double interpolate(double a, double b, double u) { return a + (b - a) * u; }
inline Eigen::Vector3d interpolate(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double u) {
  return a + (b - a) * u;
}
inline Eigen::Quaterniond interpolate(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b, double u) {
  return a.normalized().slerp(u, b.normalized()).normalized();
}

template <class T>
class TimeBuffer {
 public:
  static constexpr double kExtrapolate_s = 0.02;

  explicit TimeBuffer(double span_s) : span_s_(span_s) {}

  void push(double t, const T& v) {
    if (!buf_.empty()) {
      if (t < buf_.back().first) return;
      if (t == buf_.back().first) {
        buf_.back().second = v;
        return;
      }
    }
    buf_.emplace_back(t, v);
    while (buf_.size() > 1 && buf_.front().first < t - span_s_) buf_.pop_front();
  }

  std::optional<T> at(double t) const {
    if (buf_.empty()) return std::nullopt;
    if (t < buf_.front().first) return std::nullopt;
    if (t >= buf_.back().first) {
      if (t > buf_.back().first + kExtrapolate_s) return std::nullopt;
      return buf_.back().second;
    }
    // First sample with stamp > t; buf_ is sorted, and t lies in [front, back).
    std::size_t hi = 1;
    while (buf_[hi].first <= t) ++hi;
    const auto& a = buf_[hi - 1];
    const auto& b = buf_[hi];
    const double u = (t - a.first) / (b.first - a.first);
    return interpolate(a.second, b.second, u);
  }

  std::optional<T> latest() const {
    if (buf_.empty()) return std::nullopt;
    return buf_.back().second;
  }

  // Stamp of the newest sample (nullopt if empty).
  std::optional<double> latestTime() const {
    if (buf_.empty()) return std::nullopt;
    return buf_.back().first;
  }

  std::size_t size() const { return buf_.size(); }
  void clear() { buf_.clear(); }

 private:
  double span_s_;
  std::deque<std::pair<double, T>> buf_;
};

}  // namespace landing_core
