// Frame-transform sign tests (plan Task 3, process.md §5).
//
// Conventions used by every test:
//   - Pad yaw 0: x_M = east, y_M = down (into the pad), z_M = north.
//   - R_MN = [[0,1,0],[0,0,1],[1,0,0]]   (NED -> M)
//   - Consistent sensor attitude: R_MS = R_MN * R_NB * R_BS.
//     Level drone with PX4 yaw 0 (nose north) -> R_MS = I.
//   - Sim mount t_BS = (0,0,0.127). Sensor height h = 1.0 -> p_MS = (0,-1,0).
#include <gtest/gtest.h>

#include <cmath>

#include "landing_core/frames.hpp"

using landing_core::MountConfig;
using landing_core::PoseSample;
using landing_core::BearingSample;
namespace lc = landing_core;

namespace {

constexpr double kEps = 1e-9;
constexpr double kDeg = M_PI / 180.0;

Eigen::Matrix3d R_MN() {
  Eigen::Matrix3d R;
  R << 0, 1, 0,
       0, 0, 1,
       1, 0, 0;
  return R;
}

MountConfig simMount() {
  MountConfig m;
  m.R_BS = lc::vendorR_BS();
  m.t_BS = Eigen::Vector3d(0, 0, 0.127);
  return m;
}

// Sensor pose sample that is consistent with drone attitude q_NB and the pad yaw 0.
PoseSample consistentSample(const Eigen::Vector3d& p_MS, const Eigen::Quaterniond& q_NB,
                            const MountConfig& m) {
  PoseSample s;
  s.t = 0.0;
  s.p_MS = p_MS;
  s.q_MS = Eigen::Quaterniond(R_MN() * q_NB.toRotationMatrix() * m.R_BS);
  s.var_pos = Eigen::Vector3d::Constant(1e-4);
  s.var_att = Eigen::Vector3d::Constant(1e-5);
  return s;
}

Eigen::Quaterniond yawNed(double yaw_rad) {
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()));
}

void expectVecNear(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double tol) {
  EXPECT_NEAR(a.x(), b.x(), tol) << "a=" << a.transpose() << " b=" << b.transpose();
  EXPECT_NEAR(a.y(), b.y(), tol) << "a=" << a.transpose() << " b=" << b.transpose();
  EXPECT_NEAR(a.z(), b.z(), tol) << "a=" << a.transpose() << " b=" << b.transpose();
}

}  // namespace

TEST(Frames, VendorMountMatrix) {
  Eigen::Matrix3d expected;
  expected << 0, 0, 1,
              1, 0, 0,
              0, 1, 0;
  EXPECT_TRUE(lc::vendorR_BS().isApprox(expected, kEps));
}

TEST(Frames, HoverOverPadLevel) {
  const MountConfig m = simMount();
  PoseSample s = consistentSample(Eigen::Vector3d(0, -1, 0), Eigen::Quaterniond::Identity(), m);
  // Level + yaw 0 must give R_MS = I (the plan's stated convention).
  ASSERT_TRUE(s.q_MS.toRotationMatrix().isApprox(Eigen::Matrix3d::Identity(), kEps));
  s.q_MS = Eigen::Quaterniond::Identity();

  expectVecNear(lc::padInSensor(s), Eigen::Vector3d(0, 1, 0), kEps);
  const Eigen::Vector3d r_N = lc::padRelNed(s, m, Eigen::Quaterniond::Identity());
  expectVecNear(r_N, Eigen::Vector3d(0, 0, 1.127), kEps);
  EXPECT_NEAR(lc::sensorHeightAbovePad(r_N, m, Eigen::Quaterniond::Identity()), 1.0, kEps);
}

TEST(Frames, NorthOffsetSignTest) {
  // Drone 1 m north of the pad -> the pad is south (negative N).
  const MountConfig m = simMount();
  PoseSample s = consistentSample(Eigen::Vector3d(0, -1, +1), Eigen::Quaterniond::Identity(), m);
  const Eigen::Vector3d r_N = lc::padRelNed(s, m, Eigen::Quaterniond::Identity());
  EXPECT_NEAR(r_N.x(), -1.0, kEps);
  EXPECT_NEAR(r_N.y(), 0.0, kEps);
}

TEST(Frames, EastOffsetSignTest) {
  // Drone 1 m east of the pad -> the pad is west (negative E).
  const MountConfig m = simMount();
  PoseSample s = consistentSample(Eigen::Vector3d(+1, -1, 0), Eigen::Quaterniond::Identity(), m);
  const Eigen::Vector3d r_N = lc::padRelNed(s, m, Eigen::Quaterniond::Identity());
  EXPECT_NEAR(r_N.y(), -1.0, kEps);
  EXPECT_NEAR(r_N.x(), 0.0, kEps);
}

TEST(Frames, YawInvariantHeading) {
  const MountConfig m = simMount();
  const Eigen::Vector3d p_MS(0.3, -1.0, 0.2);  // off-centre so a yaw error would show
  const Eigen::Quaterniond q0 = Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond q30 = yawNed(30.0 * kDeg);

  const PoseSample s0 = consistentSample(p_MS, q0, m);
  const PoseSample s30 = consistentSample(p_MS, q30, m);

  expectVecNear(lc::padHeadingNed(s0, m, q0), Eigen::Vector3d(1, 0, 0), kEps);
  expectVecNear(lc::padHeadingNed(s30, m, q30), Eigen::Vector3d(1, 0, 0), kEps);

  const Eigen::Vector3d r0 = lc::padRelNed(s0, m, q0);
  const Eigen::Vector3d r30 = lc::padRelNed(s30, m, q30);
  EXPECT_NEAR(r30.x(), r0.x(), kEps);
  EXPECT_NEAR(r30.y(), r0.y(), kEps);

  // process.md §5: the pad direction in B rotates opposite to the yaw.
  const Eigen::Vector3d pB0 = q0.conjugate() * r0;
  const Eigen::Vector3d pB30 = q30.conjugate() * r30;
  const double az0 = std::atan2(pB0.y(), pB0.x());
  const double az30 = std::atan2(pB30.y(), pB30.x());
  EXPECT_NEAR(std::remainder(az30 - az0, 2 * M_PI), -30.0 * kDeg, 1e-9);
}

TEST(Frames, RollCompensation) {
  // Drone rolled 10 deg (and yawed, for good measure) with the pad directly below the body
  // origin. Without the R_NB step the 0.127 m lever arm and the tilted boresight would
  // both show up as a horizontal offset.
  const MountConfig m = simMount();
  const Eigen::Quaterniond q_NB =
      yawNed(40.0 * kDeg) * Eigen::Quaterniond(Eigen::AngleAxisd(10.0 * kDeg, Eigen::Vector3d::UnitX()));
  const Eigen::Vector3d r_true(0, 0, 1.5);            // pad minus body origin, NED
  const Eigen::Vector3d sensor_minus_pad_N = -r_true + q_NB * m.t_BS;
  const Eigen::Vector3d p_MS = R_MN() * sensor_minus_pad_N;

  const PoseSample s = consistentSample(p_MS, q_NB, m);
  const Eigen::Vector3d r_N = lc::padRelNed(s, m, q_NB);
  EXPECT_LT(r_N.head<2>().norm(), 1e-9);
  EXPECT_NEAR(r_N.z(), 1.5, 1e-9);
}

TEST(Frames, CovarianceRotatesAndFloors) {
  // Level, yaw 0: R_NM = R_MN^T, so var_x (M east) -> N y, var_y (M down) -> N z,
  // var_z (M north) -> N x. Floor adds floor^2 on the diagonal.
  const MountConfig m = simMount();
  PoseSample s = consistentSample(Eigen::Vector3d(0, -1, 0), Eigen::Quaterniond::Identity(), m);
  s.var_pos = Eigen::Vector3d(1e-4, 4e-4, 9e-4);
  const Eigen::Matrix3d C = lc::covPosNed(s, m, Eigen::Quaterniond::Identity(), 0.01);
  EXPECT_NEAR(C(0, 0), 9e-4 + 1e-4, kEps);
  EXPECT_NEAR(C(1, 1), 1e-4 + 1e-4, kEps);
  EXPECT_NEAR(C(2, 2), 4e-4 + 1e-4, kEps);
  EXPECT_NEAR(C(0, 1), 0.0, kEps);
  EXPECT_TRUE(C.isApprox(C.transpose(), kEps));
}

TEST(Frames, BearingStraightDown) {
  const MountConfig m = simMount();
  BearingSample b{0.0, 1668, 0.0, 0.0};
  const Eigen::Vector3d ray = lc::bearingRayNed(b, m, Eigen::Quaterniond::Identity());
  expectVecNear(ray, Eigen::Vector3d(0, 0, 1), kEps);
  const auto r = lc::padRelFromBearing(ray, 5.0);
  ASSERT_TRUE(r.has_value());
  expectVecNear(*r, Eigen::Vector3d(0, 0, 5), kEps);
}

TEST(Frames, BearingRayIsUnitAndSigned) {
  // Positive x_angle = sensor +x = body right = east at yaw 0.
  const MountConfig m = simMount();
  BearingSample b{0.0, 1668, std::atan(0.5), 0.0};
  const Eigen::Vector3d ray = lc::bearingRayNed(b, m, Eigen::Quaterniond::Identity());
  EXPECT_NEAR(ray.norm(), 1.0, kEps);
  EXPECT_GT(ray.y(), 0.0);
  EXPECT_NEAR(ray.y() / ray.z(), 0.5, kEps);
}

TEST(Frames, BearingHorizontalRejected) {
  const Eigen::Vector3d ray = Eigen::Vector3d(1.0, 0.0, 0.05).normalized();
  EXPECT_FALSE(lc::padRelFromBearing(ray, 5.0).has_value());
}
