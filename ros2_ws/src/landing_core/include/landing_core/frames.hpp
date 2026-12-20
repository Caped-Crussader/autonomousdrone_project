// landing_core/frames.hpp — transforms from Kipa samples to pad-relative NED (process.md §5).
//
// Chain for one 6DOF sample (R_MS, p_MS):
//   p_S = -R_MS^T p_MS                 pad centre in the sensor frame
//   p_B = R_BS p_S + t_BS              pad centre in the body frame
//   r_N = R_NB p_B                     pad centre minus body origin, NED
// R_NB comes from PX4 vehicle_attitude.q (FRD -> NED, w,x,y,z), interpolated to the
// sample stamp. Applying R_NB is what removes roll and pitch.
#pragma once

#include <optional>

#include "landing_core/types.hpp"

namespace landing_core {

// Vendor-confirmed mount: sensor x -> body right, sensor y -> body down, sensor z -> body forward.
// [[0,0,1],[1,0,0],[0,1,0]]
Eigen::Matrix3d vendorR_BS();

// Pad centre in the sensor frame: p_S = -R_MS^T p_MS.
Eigen::Vector3d padInSensor(const PoseSample& s);

// Pad centre minus body origin, in NED.
Eigen::Vector3d padRelNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB);

// Position covariance of padRelNed: R_NM diag(var_pos) R_NM^T + floor^2 I,
// with R_NM = R_NB R_BS R_MS^T.
Eigen::Matrix3d covPosNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB,
                          double floor_m);

// Pad "front" direction (unit z_M) expressed in NED.
Eigen::Vector3d padHeadingNed(const PoseSample& s, const MountConfig& m, const Eigen::Quaterniond& q_NB);

// Unit ray towards a beacon in NED, from its relative angles.
Eigen::Vector3d bearingRayNed(const BearingSample& b, const MountConfig& m, const Eigen::Quaterniond& q_NB);

// Pad position relative to the body from a NED ray and the body height above the pad:
// ray * (h / ray.z). nullopt when the ray is too close to horizontal (ray_N.z() < 0.1).
std::optional<Eigen::Vector3d> padRelFromBearing(const Eigen::Vector3d& ray_N, double h_body_above_pad);

// Sensor height above the pad from a body-relative pad vector: r_N.z - (R_NB t_BS).z.
double sensorHeightAbovePad(const Eigen::Vector3d& r_N, const MountConfig& m, const Eigen::Quaterniond& q_NB);

}  // namespace landing_core
