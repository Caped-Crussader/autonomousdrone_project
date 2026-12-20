// landing_core frames — see frames.hpp for the transform chain (process.md §5).
#include "landing_core/frames.hpp"

#include <cmath>

namespace landing_core {

namespace {
// Rotation M -> N for one sample: R_NM = R_NB R_BS R_MS^T.
Eigen::Matrix3d R_NM(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB) {
  return q_NB.normalized().toRotationMatrix() * m.R_BS * s.q_MS.normalized().toRotationMatrix().transpose();
}
}  // namespace

Eigen::Matrix3d vendorR_BS() {
  Eigen::Matrix3d R;
  R << 0, 0, 1,
       1, 0, 0,
       0, 1, 0;
  return R;
}

Eigen::Vector3d padInSensor(const PoseSample& s) {
  return -(s.q_MS.normalized().toRotationMatrix().transpose() * s.p_MS);
}

Eigen::Vector3d padRelNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB) {
  const Eigen::Vector3d p_B = m.R_BS * padInSensor(s) + m.t_BS;
  return q_NB.normalized() * p_B;
}

Eigen::Matrix3d covPosNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB,
                          double floor_m) {
  const Eigen::Matrix3d R = R_NM(s, m, q_NB);
  Eigen::Matrix3d C = R * s.var_pos.asDiagonal() * R.transpose();
  C += (floor_m * floor_m) * Eigen::Matrix3d::Identity();
  return 0.5 * (C + C.transpose());  // keep exactly symmetric
}

Eigen::Vector3d padHeadingNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB) {
  return (R_NM(s, m, q_NB) * Eigen::Vector3d::UnitZ()).normalized();
}

Eigen::Vector3d bearingRayNed(const BearingSample& b, const MountConfig& m, const Eigen::Quaterniond& q_NB) {
  const Eigen::Vector3d d_S(std::tan(b.x_angle), 1.0, std::tan(b.z_angle));
  return (q_NB.normalized() * (m.R_BS * d_S)).normalized();
}

std::optional<Eigen::Vector3d> padRelFromBearing(const Eigen::Vector3d& ray_N, double h_body_above_pad) {
  if (ray_N.z() < 0.1) return std::nullopt;
  return ray_N * (h_body_above_pad / ray_N.z());
}

double sensorHeightAbovePad(const Eigen::Vector3d& r_N, const MountConfig& m, const Eigen::Quaterniond& q_NB) {
  return r_N.z() - (q_NB.normalized() * m.t_BS).z();
}

}  // namespace landing_core
