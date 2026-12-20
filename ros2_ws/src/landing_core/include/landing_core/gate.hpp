// landing_core/gate.hpp — decides whether a 6DOF sample may be used (process.md §6).
//
// Pose6Dof.valid is always true, so the gate never looks at it. Checks run in this
// order; the first failure wins:
//   1. Staleness   now - s.t > stale_s                                   -> RejectStale
//   2. Variance    sqrt(max var_pos) > max(sigma_pos_max_m, sigma_pos_rel_per_m*|p_MS|), or
//                  sqrt(max var_att) > sigma_att_max_deg (in rad), or
//                  any non-finite variance, position or attitude value  -> RejectVariance
//   3. Freeze      freeze_count consecutive bit-identical p_MS
//                  (the count includes the current sample)               -> RejectFrozen
//   4. Settling    after a gap > gap_s between consecutive samples, the
//                  next settle_count samples that pass 1-3               -> RejectSettling
//   5. Innovation  mahalanobis_sq > chi2_gate                            -> RejectInnovation
//                  after drift_reinit_count consecutive RejectInnovation,
//                  the next one, if reinit_allowed                      -> ReinitEstimator
// Otherwise Accept. Gap and freeze tracking see every sample, whatever its verdict.
#pragma once

#include <optional>

#include "landing_core/types.hpp"

namespace landing_core {

struct GateConfig {
  double stale_s = 0.030;
  double sigma_pos_max_m = 0.05;
  // Position-variance limit = max(sigma_pos_max_m, sigma_pos_rel_per_m * |p_MS|).
  // 0 = the fixed limit of process.md §6. Sim starting value 0.03 (sima worklog,
  // "sigma gate vs homing floor"); pending team sign-off and the §9 outdoor sweep.
  double sigma_pos_rel_per_m = 0.0;
  double sigma_att_max_deg = 2.0;
  int freeze_count = 3;
  int settle_count = 20;
  double gap_s = 0.2;
  double lost_s = 0.3;
  double chi2_gate = 11.345;  // chi^2 99 %, 3 DOF
  int drift_reinit_count = 20;
};

enum class Verdict {
  Accept,
  RejectStale,
  RejectVariance,
  RejectFrozen,
  RejectSettling,
  RejectInnovation,
  ReinitEstimator
};

const char* toString(Verdict v);

class MeasurementGate {
 public:
  explicit MeasurementGate(GateConfig c);
  // mahalanobis_sq: from PadEstimator (nullopt if the estimator is not initialised;
  // the innovation check is then skipped).
  // reinit_allowed: false at/below commit height.
  Verdict evaluate(const PoseSample& s, double now, std::optional<double> mahalanobis_sq, bool reinit_allowed);
  // True if an Accept or ReinitEstimator happened within lost_s of `now`.
  bool sixdofTrusted(double now) const;
  void reset();
  const GateConfig& config() const { return c_; }

 private:
  GateConfig c_;
  bool have_prev_ = false;
  double prev_t_ = 0.0;
  Eigen::Vector3d prev_p_ = Eigen::Vector3d::Zero();
  int freeze_run_ = 0;
  int settle_remaining_ = 0;
  int innovation_run_ = 0;
  std::optional<double> last_trusted_t_;
};

}  // namespace landing_core
