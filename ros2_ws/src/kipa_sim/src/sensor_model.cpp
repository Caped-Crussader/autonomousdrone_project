// kipa_sim sensor model — see sensor_model.hpp and plan Task 7 "Algorithm".
#include "kipa_sim/sensor_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace kipa_sim {

namespace {
constexpr double kDeg = M_PI / 180.0;
constexpr double kQ = 19660.0 / 65536.0;  // 0.299988, the vendor map's fixed-point value
constexpr double kDegradeRamp_s = 0.3;
constexpr double kDegradeFreeze_s = 0.25;
constexpr double kJumpMin_m = 0.10, kJumpMax_m = 0.35;
constexpr double kSigmaPeakMin_m = 0.15, kSigmaPeakMax_m = 0.9;
}  // namespace

// ---------------------------------------------------------------- beacons / config

std::vector<Beacon> defaultBeacons() {
  return {
      Beacon{1665, Eigen::Vector3d(-kQ, 0, kQ), true, false},
      Beacon{1678, Eigen::Vector3d(-kQ, 0, 0), true, false},
      Beacon{1672, Eigen::Vector3d(-kQ, 0, -kQ), true, false},
      Beacon{1664, Eigen::Vector3d(kQ, 0, kQ), true, false},
      Beacon{1671, Eigen::Vector3d(kQ, 0, 0), true, false},
      Beacon{1677, Eigen::Vector3d(kQ, 0, -kQ), true, false},
      Beacon{1668, Eigen::Vector3d(0.0, -0.015, 0.29), false, true},
  };
}

std::vector<Beacon> loadBeaconsYaml(const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node list = root["beacons"];
  if (!list || !list.IsSequence()) throw std::runtime_error(path + ": missing 'beacons' sequence");
  std::vector<Beacon> out;
  for (const auto& n : list) {
    Beacon b;
    b.id = n["id"].as<uint32_t>();
    b.p_M = Eigen::Vector3d(n["x"].as<double>(), n["y"].as<double>(), n["z"].as<double>());
    b.mapped = n["mapped"].as<bool>();
    b.high_power = n["high_power"].as<bool>();
    out.push_back(b);
  }
  return out;
}

double biasSigmaPos(double d_m, const SensorModelConfig& c) {
  const std::vector<double>& d = c.sigma_table_d_m;
  const std::vector<double>& s = c.sigma_table_m;
  if (d_m <= d.front()) return s.front();
  size_t i = 1;
  while (i + 1 < d.size() && d_m > d[i]) ++i;  // segment [i-1, i]; the last one extrapolates
  return s[i - 1] + (d_m - d[i - 1]) * (s[i] - s[i - 1]) / (d[i] - d[i - 1]);
}

double quantizeVariance(double var) {
  constexpr double q16 = 1.0 / 65536.0;
  return std::floor(std::max(0.0, var) / q16) * q16;
}

// ---------------------------------------------------------------- frames

Eigen::Matrix3d R_padlink_M() {
  Eigen::Matrix3d R;
  R << 1, 0, 0,
       0, 0, 1,
       0, -1, 0;
  return R;
}

Eigen::Isometry3d truthToSensorPose(const Eigen::Isometry3d& T_W_bodyFLU, const Eigen::Isometry3d& T_W_padlink,
                                    const Eigen::Matrix3d& R_BS, const Eigen::Vector3d& t_BS) {
  Eigen::Isometry3d T_FLU_FRD = Eigen::Isometry3d::Identity();
  T_FLU_FRD.linear() = Eigen::Vector3d(1, -1, -1).asDiagonal();
  Eigen::Isometry3d T_FRD_S = Eigen::Isometry3d::Identity();
  T_FRD_S.linear() = R_BS;
  T_FRD_S.translation() = t_BS;
  Eigen::Isometry3d T_padlink_M = Eigen::Isometry3d::Identity();
  T_padlink_M.linear() = R_padlink_M();

  const Eigen::Isometry3d T_W_S = T_W_bodyFLU * T_FLU_FRD * T_FRD_S;
  return (T_W_padlink * T_padlink_M).inverse(Eigen::Isometry) * T_W_S;
}

Eigen::Quaterniond nedFromFluEnu(const Eigen::Quaterniond& q_W_FLU) {
  Eigen::Matrix3d R_NED_ENU;
  R_NED_ENU << 0, 1, 0,
               1, 0, 0,
               0, 0, -1;
  const Eigen::Matrix3d R_FLU_FRD = Eigen::Vector3d(1, -1, -1).asDiagonal();
  return Eigen::Quaterniond(R_NED_ENU * q_W_FLU.normalized().toRotationMatrix() * R_FLU_FRD).normalized();
}

// ---------------------------------------------------------------- SensorModel

SensorModel::SensorModel(SensorModelConfig c) : c_(std::move(c)), rng_(c_.seed) {
  const std::vector<double>& d = c_.sigma_table_d_m;
  const std::vector<double>& s = c_.sigma_table_m;
  if (d.size() < 2 || d.size() != s.size())
    throw std::invalid_argument("SensorModel: sigma_table_d_m / sigma_table_m need >= 2 points of equal count");
  for (size_t i = 0; i < d.size(); ++i) {
    if (!(s[i] > 0.0)) throw std::invalid_argument("SensorModel: sigma_table_m values must be > 0");
    if (i > 0 && !(d[i] > d[i - 1]))
      throw std::invalid_argument("SensorModel: sigma_table_d_m must be strictly increasing");
  }
  redrawBias();
}

bool SensorModel::faultActive() const { return mode_ != Mode::Normal; }

Eigen::Vector3d SensorModel::gauss3(double sigma) {
  const double x = n01_(rng_), y = n01_(rng_), z = n01_(rng_);
  return sigma * Eigen::Vector3d(x, y, z);
}

Eigen::Vector3d SensorModel::randomDirection() {
  Eigen::Vector3d v = gauss3(1.0);
  while (v.norm() < 1e-9) v = gauss3(1.0);
  return v.normalized();
}

double SensorModel::uniform(double a, double b) { return a + (b - a) * u01_(rng_); }

void SensorModel::redrawBias() {
  // Stationary draw: u ~ N(0,1); b (lag of u) has variance 1/2.
  u_pos_ = gauss3(1.0);
  b_pos_ = gauss3(std::sqrt(0.5));
  u_att_ = gauss3(1.0);
  b_att_ = gauss3(std::sqrt(0.5));
}

void SensorModel::enterLost(double t, double wait_s, bool jump_on_relock, double jump_m) {
  mode_ = Mode::Lost;
  t_mode_ = t;
  relock_wait_s_ = wait_s;
  jump_on_relock_ = jump_on_relock;
  relock_jump_m_ = jump_m;
  avail_since_.reset();
  frozen_.reset();
}

bool SensorModel::injectFault(uint8_t kind, double duration_s, double jump_m) {
  if (pending_kind_ || !(jump_m >= 0.0)) return false;
  if (kind == kFaultDegrade) {
    if (mode_ != Mode::Normal || !avail_last_) return false;  // nothing to degrade
  } else if (kind == kFaultDropout) {
    if (!(duration_s > 0.0)) return false;
  } else {
    return false;
  }
  pending_kind_ = kind;
  pending_duration_s_ = duration_s;
  pending_jump_m_ = jump_m;
  return true;
}

bool SensorModel::visible(const Beacon& b, const Eigen::Isometry3d& T_M_S, double* radial_deg) const {
  const Eigen::Vector3d p_S = T_M_S.inverse(Eigen::Isometry) * b.p_M;
  const double d = p_S.norm();
  // Radial angle from the boresight. For p_S.y > 0 this equals atan(sqrt(tan^2 xa + tan^2 za)).
  const double theta_deg = (d > 0 ? std::acos(std::clamp(p_S.y() / d, -1.0, 1.0)) : 0.0) / kDeg;
  if (radial_deg) *radial_deg = theta_deg;
  if (p_S.y() <= 0.0) return false;
  if (theta_deg > c_.fov_max_deg) return false;

  const double dmin = b.high_power ? c_.hp_min_m : c_.small_min_m;
  const double dmax = b.high_power ? c_.hp_max_m * c_.outdoor_scale_1668 : c_.small_max_m * c_.outdoor_scale;
  if (d < dmin || d > dmax) return false;

  // Emission cone: angle between the pad up-normal (-y_M) and the direction beacon -> sensor.
  const Eigen::Vector3d to_sensor = (T_M_S.translation() - b.p_M).normalized();
  const double emit_deg = std::acos(std::clamp(-to_sensor.y(), -1.0, 1.0)) / kDeg;
  return emit_deg <= (b.high_power ? c_.hp_emit_deg : c_.small_emit_deg);
}

bool SensorModel::nonCollinear(const std::vector<Eigen::Vector3d>& pts) {
  for (size_t i = 0; i < pts.size(); ++i)
    for (size_t j = i + 1; j < pts.size(); ++j)
      for (size_t k = j + 1; k < pts.size(); ++k)
        if (0.5 * (pts[j] - pts[i]).cross(pts[k] - pts[i]).norm() > 0.01) return true;
  return false;
}

Frame SensorModel::step(const Truth& truth) {
  const double t = truth.t;
  const double dt = t_prev_ ? std::max(0.0, t - *t_prev_) : 1.0 / c_.frame_rate_hz;
  t_prev_ = t;

  Frame f;
  f.t = t + c_.latency_s;
  f.seq = ++seq_;

  // ---- slow, smooth bias processes (evolve every frame, pose or not)
  const double a = std::exp(-dt / c_.bias_tau_s);
  const double s = std::sqrt(std::max(0.0, 1.0 - a * a));
  u_pos_ = a * u_pos_ + gauss3(s);
  b_pos_ = a * b_pos_ + (1.0 - a) * u_pos_;
  u_att_ = a * u_att_ + gauss3(s);
  b_att_ = a * b_att_ + (1.0 - a) * u_att_;
  relock_offset_ *= a;

  // ---- per-beacon visibility and relative angles
  const Eigen::Isometry3d T_S_M = truth.T_M_S.inverse(Eigen::Isometry);
  std::vector<Eigen::Vector3d> mapped_seen;
  for (const Beacon& b : c_.beacons) {
    double theta = 0;
    if (!visible(b, truth.T_M_S, &theta)) continue;
    if (theta > c_.fov_nominal_deg) {
      const double p = (c_.fov_max_deg - theta) / (c_.fov_max_deg - c_.fov_nominal_deg);
      if (u01_(rng_) >= p) continue;
    }
    const Eigen::Vector3d p_S = T_S_M * b.p_M;
    const double d = p_S.norm();
    AngleOut ao;
    ao.id = b.id;
    ao.x_angle = std::atan2(p_S.x(), p_S.y()) + c_.angle_noise_rad * n01_(rng_);
    ao.z_angle = std::atan2(p_S.z(), p_S.y()) + c_.angle_noise_rad * n01_(rng_);
    ao.intensity = std::min(150.0, 20.0 / (d * d));          // cosmetic
    ao.width = 0.06 / d * (b.high_power ? 80.0 : 1.0);        // cosmetic
    f.angles.push_back(ao);
    f.fov.emplace_back(b.id, static_cast<uint8_t>(theta < 45.0 ? 3 : (theta < 55.0 ? 2 : 1)));
    if (b.mapped) mapped_seen.push_back(b.p_M);
  }
  const bool avail = mapped_seen.size() >= 3 && nonCollinear(mapped_seen);
  avail_last_ = avail;

  auto startDegrade = [&](double jump_m) {
    mode_ = Mode::DegradeRamp;
    t_mode_ = t;
    sigma_peak_ = uniform(kSigmaPeakMin_m, kSigmaPeakMax_m);
    const double mag = jump_m > 0.0 ? jump_m : uniform(kJumpMin_m, kJumpMax_m);
    degrade_jump_ = randomDirection() * mag;
  };

  // ---- fault injection / spontaneous degrade
  if (pending_kind_) {
    if (*pending_kind_ == kFaultDegrade && mode_ == Mode::Normal && avail) {
      startDegrade(pending_jump_m_);
    } else if (*pending_kind_ == kFaultDropout) {
      enterLost(t, pending_duration_s_, true, pending_jump_m_);
    }
    pending_kind_.reset();
  } else if (mode_ == Mode::Normal && avail && c_.degrade_rate_per_s > 0.0) {
    if (u01_(rng_) < c_.degrade_rate_per_s * dt) startDegrade(0.0);
  }

  // ---- geometric loss
  if (mode_ != Mode::Lost && !avail) enterLost(t, c_.relocalize_s, mode_ == Mode::Normal, 0.0);

  // ---- degrade timeline
  if (mode_ == Mode::DegradeRamp && t - t_mode_ >= kDegradeRamp_s) {
    mode_ = Mode::DegradeFreeze;
    t_mode_ = t;  // frozen_ already holds the last ramp output
  }
  if (mode_ == Mode::DegradeFreeze && t - t_mode_ >= kDegradeFreeze_s) {
    enterLost(t, c_.relocalize_s, false, 0.0);  // relock snaps back: that is the jump
  }

  // ---- LOST: relock after continuous availability
  if (mode_ == Mode::Lost) {
    if (avail) {
      if (!avail_since_) avail_since_ = t;
    } else {
      avail_since_.reset();
    }
    if (avail_since_ && t - *avail_since_ >= relock_wait_s_ - 1e-9) {
      mode_ = Mode::Normal;
      if (jump_on_relock_) {
        redrawBias();
        const double mag = relock_jump_m_ > 0.0 ? relock_jump_m_ : uniform(kJumpMin_m, kJumpMax_m);
        relock_offset_ = randomDirection() * mag;
      }
    }
  }

  // ---- pose output
  auto noisyPose = [&](double sigma_report, const Eigen::Vector3d& extra) {
    const Eigen::Vector3d p_true = truth.T_M_S.translation();
    const double sigma = biasSigmaPos(p_true.norm(), c_);
    const double att_sigma = c_.att_bias_deg * kDeg;
    PoseOut po;
    po.p = p_true + std::sqrt(2.0) * sigma * c_.pos_bias_scale * b_pos_ + gauss3(c_.jitter_pos_m) + relock_offset_ +
           extra;
    const Eigen::Vector3d dtheta = std::sqrt(2.0) * att_sigma * b_att_ + gauss3(c_.att_jitter_deg * kDeg);
    Eigen::Quaterniond q(truth.T_M_S.linear());
    if (dtheta.norm() > 0.0) q = q * Eigen::Quaterniond(Eigen::AngleAxisd(dtheta.norm(), dtheta.normalized()));
    po.q = q.normalized();
    po.var_pos = Eigen::Vector3d::Constant(quantizeVariance(sigma_report * sigma_report));
    po.var_att = Eigen::Vector3d::Constant(quantizeVariance(att_sigma * att_sigma));
    return po;
  };

  switch (mode_) {
    case Mode::Normal:
      f.pose = noisyPose(biasSigmaPos(truth.T_M_S.translation().norm(), c_), Eigen::Vector3d::Zero());
      break;
    case Mode::DegradeRamp: {
      const double frac = std::clamp((t - t_mode_) / kDegradeRamp_s, 0.0, 1.0);
      const double nominal = biasSigmaPos(truth.T_M_S.translation().norm(), c_);
      f.pose = noisyPose(nominal + frac * (sigma_peak_ - nominal), frac * degrade_jump_);
      frozen_ = f.pose;
      break;
    }
    case Mode::DegradeFreeze: {
      PoseOut po = *frozen_;  // bit-identical position and attitude
      po.var_pos = Eigen::Vector3d::Constant(quantizeVariance(sigma_peak_ * sigma_peak_));
      f.pose = po;
      break;
    }
    case Mode::Lost:
      break;  // the sensor simply outputs nothing
  }
  f.fault_active = (mode_ != Mode::Normal);
  return f;
}

}  // namespace kipa_sim
