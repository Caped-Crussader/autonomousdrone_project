// kipa_sim/sensor_model.hpp — simulated Sixdof Kipa sensor (plan Task 7). No ROS.
//
// Frames: M pad map (beacons in x–z, +y into the pad), S sensor (+x right, +y boresight).
// One step() = one sensor frame (380 Hz). The model reproduces what the real sensor does,
// including how it fails (process.md §2, fact-check C3):
//   - visibility: 60 deg radial cone fading to 0 at 65 deg, per-beacon range, emission cone;
//   - 6DOF only with >= 3 mapped, non-collinear beacons;
//   - position error = slow, smooth bias (sigma = biasSigmaPos(d)) + tiny white jitter;
//   - failures are silent: no `valid` flag, variance ramps, position freezes, output stops,
//     and the pose jumps 10–35 cm on relock.
#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace kipa_sim {

// Fault kinds. MUST match falcon_interfaces/srv/InjectFault.srv (DEGRADE=1, DROPOUT=2);
// this library is ROS-free, so it cannot include the generated header.
constexpr uint8_t kFaultDegrade = 1;
constexpr uint8_t kFaultDropout = 2;

struct Beacon {
  uint32_t id = 0;
  Eigen::Vector3d p_M = Eigen::Vector3d::Zero();
  bool mapped = true;
  bool high_power = false;
};

// The 7 beacons of the pad (6 mapped + unmapped 1668), as in config/beacons.yaml.
std::vector<Beacon> defaultBeacons();
// Load a beacons.yaml file (format: see config/beacons.yaml). Throws on a malformed file.
std::vector<Beacon> loadBeaconsYaml(const std::string& path);

struct SensorModelConfig {
  std::vector<Beacon> beacons = defaultBeacons();
  double fov_nominal_deg = 60, fov_max_deg = 65;
  double small_min_m = 0.15, small_max_m = 8.0, outdoor_scale = 0.72, small_emit_deg = 80;
  double hp_min_m = 0.40, hp_max_m = 21.1, outdoor_scale_1668 = 0.80, hp_emit_deg = 65;
  double frame_rate_hz = 380.0, latency_s = 1.0 / 380.0;
  // Noise. jitter_* are WHITE-noise sigmas. That is what fact-check C3's "jitter 0.35–0.65 mm"
  // is: tools/falcon_log_analysis/pose_stats.py prints std(second difference) / sqrt(6)
  // ("pos 2nd-diff std/sqrt6" = 0.348, 0.537, 0.652 mm on the real log), and for white noise
  // std(second difference) = sqrt(6) sigma. (Task 7 divided by sqrt(6) a second time; fixed
  // in Task 9, see the sima worklog.)
  double bias_tau_s = 0.5, jitter_pos_m = 0.0005, att_bias_deg = 0.4, att_jitter_deg = 0.01,
         angle_noise_rad = 0.0007;
  double pos_bias_scale = 1.0;  // multiplies biasSigmaPos(d); 0 = no position bias (tests)
  // Position sigma (reported, and the bias's stationary sigma) vs sensor-to-map-origin
  // distance d: piecewise linear through these points, constant below the first, the last
  // segment's slope beyond the last. Defaults: the real indoor log's healthy worst-axis
  // medians per distance band (0.78, 1.03, 1.70, 2.92, 3.34 cm = 4, 7, 19, 56, 73 steps of
  // 2^-16 m^2; each table value sits mid-step, sqrt((k + 0.5) 2^-16), so the quantized-down
  // report equals the real median). Beyond 2.3 m the log has no healthy data: the
  // extrapolation is an assumption until the process.md §9 outdoor sweep replaces it.
  std::vector<double> sigma_table_d_m = {0.920, 1.076, 1.497, 2.028, 2.281};
  std::vector<double> sigma_table_m = {0.0082864, 0.0106977, 0.0172495, 0.0293619, 0.0334891};
  double relocalize_s = 3.0, degrade_rate_per_s = 1.0 / 60.0;
  uint32_t seed = 1;
};

// Position sigma vs sensor-to-map-origin distance d, from c.sigma_table_* (see above).
double biasSigmaPos(double d_m, const SensorModelConfig& c);

// Quantize a variance down to a multiple of 2^-16 (as the real sensor reports it).
double quantizeVariance(double var);

struct Truth {
  double t = 0.0;
  Eigen::Isometry3d T_M_S = Eigen::Isometry3d::Identity();  // sensor pose in pad map frame
};
struct PoseOut {
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d var_pos = Eigen::Vector3d::Zero();
  Eigen::Vector3d var_att = Eigen::Vector3d::Zero();
};
struct AngleOut {
  uint32_t id = 0;
  double x_angle = 0, z_angle = 0, intensity = 0, width = 0;
};
struct Frame {
  double t = 0.0;  // delivery time = truth.t + latency_s
  uint64_t seq = 0;
  std::optional<PoseOut> pose;  // no pose = the sensor simply did not output one
  std::vector<AngleOut> angles;
  std::vector<std::pair<uint32_t, uint8_t>> fov;  // (beacon id, sensor count)
  bool fault_active = false;                      // evaluator only; never on the real sensor
};

class SensorModel {
 public:
  // Throws std::invalid_argument on a malformed sigma table (< 2 points, lengths differ,
  // d not strictly increasing, or sigma <= 0).
  explicit SensorModel(SensorModelConfig c);
  Frame step(const Truth& truth);  // one sensor frame
  // falcon_interfaces InjectFault kinds; takes effect on the next step().
  // DEGRADE ignores duration_s. jump_m = 0 -> random in [0.10, 0.35].
  // Returns whether the fault was accepted (the InjectFault `accepted` answer):
  //   DEGRADE: only while NORMAL with 6DOF available on the last frame;
  //   DROPOUT: duration_s > 0 (any state; it overrides an ongoing episode);
  //   both: jump_m >= 0, nothing already pending; unknown kinds are refused.
  bool injectFault(uint8_t kind, double duration_s, double jump_m);
  // Deterministic geometric visibility: in front, radial angle <= fov_max_deg, range,
  // emission cone. (The probabilistic 60–65 deg fade is applied in step().)
  bool visible(const Beacon& b, const Eigen::Isometry3d& T_M_S, double* radial_deg = nullptr) const;
  static bool nonCollinear(const std::vector<Eigen::Vector3d>& pts);  // some triple with area > 0.01 m^2
  bool faultActive() const;
  const SensorModelConfig& config() const { return c_; }

 private:
  enum class Mode { Normal, DegradeRamp, DegradeFreeze, Lost };

  Eigen::Vector3d gauss3(double sigma);
  Eigen::Vector3d randomDirection();
  double uniform(double a, double b);
  void enterLost(double t, double wait_s, bool jump_on_relock, double jump_m);
  void redrawBias();

  SensorModelConfig c_;
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
  std::uniform_real_distribution<double> u01_{0.0, 1.0};

  uint64_t seq_ = 0;
  std::optional<double> t_prev_;
  bool avail_last_ = false;  // 6DOF geometrically available on the last frame

  // Smooth unit-variance bias: u = OU(tau), b = first-order lag of u (tau); output sqrt(2)*b.
  Eigen::Vector3d u_pos_, b_pos_, u_att_, b_att_;
  // Decaying relock offset (natural loss / DROPOUT), tau = bias_tau_s.
  Eigen::Vector3d relock_offset_ = Eigen::Vector3d::Zero();

  Mode mode_ = Mode::Normal;
  double t_mode_ = 0.0;
  // DEGRADE episode
  double sigma_peak_ = 0.0;
  Eigen::Vector3d degrade_jump_ = Eigen::Vector3d::Zero();
  std::optional<PoseOut> frozen_;
  // LOST
  double relock_wait_s_ = 0.0;
  std::optional<double> avail_since_;
  bool jump_on_relock_ = false;
  double relock_jump_m_ = 0.0;
  // pending injection
  std::optional<uint8_t> pending_kind_;
  double pending_duration_s_ = 0.0, pending_jump_m_ = 0.0;
};

// ---- Gazebo ground truth -> sensor pose (shared with fake_kipa_node, Task 9) ----
// Gazebo world is ENU, model frames are FLU. Pad link frame: origin at pad top-surface centre.
// R_padlink_M = [[1,0,0],[0,0,1],[0,-1,0]]  (x_M = pad +X, y_M = pad -Z (into pad), z_M = pad +Y)
Eigen::Matrix3d R_padlink_M();
// T_W_S = T_W_bodyFLU * T_FLU_FRD * (R_BS, t_BS), R_FLU_FRD = diag(1,-1,-1);
// T_M_S = (T_W_padlink * T_padlink_M)^-1 * T_W_S.
Eigen::Isometry3d truthToSensorPose(const Eigen::Isometry3d& T_W_bodyFLU, const Eigen::Isometry3d& T_W_padlink,
                                    const Eigen::Matrix3d& R_BS, const Eigen::Vector3d& t_BS);  // returns T_M_S
// q_NB (body FRD -> local NED) from a Gazebo body orientation (FLU -> world ENU):
// R_NED_ENU * R * R_FLU_FRD.
Eigen::Quaterniond nedFromFluEnu(const Eigen::Quaterniond& q_W_FLU);

}  // namespace kipa_sim
