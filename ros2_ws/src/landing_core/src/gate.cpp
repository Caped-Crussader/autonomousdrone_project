// landing_core gate — see gate.hpp for the check order (process.md §6).
#include "landing_core/gate.hpp"

#include <algorithm>
#include <cmath>

namespace landing_core {

const char* toString(Verdict v) {
  switch (v) {
    case Verdict::Accept: return "Accept";
    case Verdict::RejectStale: return "RejectStale";
    case Verdict::RejectVariance: return "RejectVariance";
    case Verdict::RejectFrozen: return "RejectFrozen";
    case Verdict::RejectSettling: return "RejectSettling";
    case Verdict::RejectInnovation: return "RejectInnovation";
    case Verdict::ReinitEstimator: return "ReinitEstimator";
  }
  return "?";
}

MeasurementGate::MeasurementGate(GateConfig c) : c_(c) {}

void MeasurementGate::reset() {
  have_prev_ = false;
  prev_t_ = 0.0;
  prev_p_.setZero();
  freeze_run_ = 0;
  settle_remaining_ = 0;
  innovation_run_ = 0;
  last_trusted_t_.reset();
}

bool MeasurementGate::sixdofTrusted(double now) const {
  return last_trusted_t_.has_value() && (now - *last_trusted_t_) <= c_.lost_s;
}

Verdict MeasurementGate::evaluate(const PoseSample& s, double now, std::optional<double> mahalanobis_sq,
                                  bool reinit_allowed) {
  // Stream tracking (every sample, whatever its verdict).
  if (have_prev_) {
    if (s.t - prev_t_ > c_.gap_s) settle_remaining_ = c_.settle_count;
    // Bit-identical comparison on purpose: real jitter (~0.5 mm) never repeats exactly.
    freeze_run_ = (s.p_MS.x() == prev_p_.x() && s.p_MS.y() == prev_p_.y() && s.p_MS.z() == prev_p_.z())
                      ? freeze_run_ + 1
                      : 1;
  } else {
    freeze_run_ = 1;
  }
  have_prev_ = true;
  prev_t_ = s.t;
  prev_p_ = s.p_MS;

  auto reject = [this](Verdict v) {
    innovation_run_ = 0;  // any other verdict breaks a run of innovation rejections
    return v;
  };

  // 1. Staleness.
  if (now - s.t > c_.stale_s) return reject(Verdict::RejectStale);

  // 2. Variance.
  const double sigma_pos = std::sqrt(s.var_pos.maxCoeff());
  const double sigma_att = std::sqrt(s.var_att.maxCoeff());
  // Healthy sigma grows with distance, so the limit may scale with it (0 = fixed limit).
  const double sigma_pos_limit = std::max(c_.sigma_pos_max_m, c_.sigma_pos_rel_per_m * s.p_MS.norm());
  if (!(sigma_pos <= sigma_pos_limit) || !(sigma_att <= c_.sigma_att_max_deg * M_PI / 180.0)) {
    return reject(Verdict::RejectVariance);  // the negated form also rejects NaN
  }
  // A non-finite position or attitude has no usable accuracy either. Without this, a NaN
  // first sample (no estimator yet -> no innovation check) would be accepted.
  if (!s.p_MS.allFinite() || !s.q_MS.coeffs().allFinite()) return reject(Verdict::RejectVariance);

  // 3. Freeze.
  if (freeze_run_ >= c_.freeze_count) return reject(Verdict::RejectFrozen);

  // 4. Settling after a gap.
  if (settle_remaining_ > 0) {
    --settle_remaining_;
    return reject(Verdict::RejectSettling);
  }

  // 5. Innovation.
  if (mahalanobis_sq.has_value() && !(*mahalanobis_sq <= c_.chi2_gate)) {
    if (innovation_run_ >= c_.drift_reinit_count && reinit_allowed) {
      innovation_run_ = 0;
      last_trusted_t_ = s.t;
      return Verdict::ReinitEstimator;
    }
    ++innovation_run_;
    return Verdict::RejectInnovation;
  }

  innovation_run_ = 0;
  last_trusted_t_ = s.t;
  return Verdict::Accept;
}

}  // namespace landing_core
