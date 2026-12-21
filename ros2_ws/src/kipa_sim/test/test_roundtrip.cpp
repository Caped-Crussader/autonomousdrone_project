// Round-trip tests (plan Task 7, Review Focus #2): Gazebo ground truth -> fake sensor ->
// landing_core inverse must give back the true pad position. If the fake sensor and the
// controller shared a wrong frame convention, the sim would still land, and hardware would
// not. These tests use the *real* landing_core library on the fake sensor's output.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "kipa_sim/fake_kipa_core.hpp"
#include "kipa_sim/sensor_model.hpp"
#include "landing_core/frames.hpp"
#include "landing_core/gate.hpp"

namespace {

const Eigen::Matrix3d& R_NED_ENU() {
  static const Eigen::Matrix3d R = (Eigen::Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();
  return R;
}

landing_core::MountConfig simMount() {
  landing_core::MountConfig m;
  m.R_BS = landing_core::vendorR_BS();
  m.t_BS = Eigen::Vector3d(0, 0, 0.127);
  return m;
}

kipa_sim::SensorModelConfig noiseOff() {
  kipa_sim::SensorModelConfig c;
  c.jitter_pos_m = 0.0;
  c.att_bias_deg = 0.0;
  c.att_jitter_deg = 0.0;
  c.angle_noise_rad = 0.0;
  c.pos_bias_scale = 0.0;
  c.degrade_rate_per_s = 0.0;
  return c;
}

Eigen::Quaterniond enuFlu(double roll, double pitch, double yaw) {
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

struct Case {
  Eigen::Isometry3d T_W_body, T_W_pad;
  Eigen::Quaterniond q_W_FLU;
};

// Seeded random scene: pad anywhere with any yaw; drone within 1.5 m horizontally and
// 0.8–4 m above it (so within 5 m), roll/pitch <= 20 deg, any yaw.
Case randomCase(std::mt19937& g) {
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  const double deg = M_PI / 180.0;
  Case c;
  c.T_W_pad = Eigen::Isometry3d::Identity();
  c.T_W_pad.linear() = Eigen::AngleAxisd(M_PI * U(g), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  c.T_W_pad.translation() = Eigen::Vector3d(10 * U(g), 10 * U(g), 0.04);
  c.q_W_FLU = enuFlu(20 * deg * U(g), 20 * deg * U(g), M_PI * U(g));
  c.T_W_body = Eigen::Isometry3d::Identity();
  c.T_W_body.linear() = c.q_W_FLU.toRotationMatrix();
  c.T_W_body.translation() =
      c.T_W_pad.translation() + Eigen::Vector3d(1.5 * U(g), 1.5 * U(g), 2.4 + 1.6 * U(g));
  return c;
}

}  // namespace

TEST(RoundTrip, GazeboYawZeroIsPx4East) {
  // Gazebo yaw 0 = nose east; PX4 must then see the body x axis pointing east (heading 90).
  const Eigen::Quaterniond q_NB = kipa_sim::nedFromFluEnu(Eigen::Quaterniond::Identity());
  EXPECT_TRUE((q_NB * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d(0, 1, 0), 1e-12));
  EXPECT_TRUE((q_NB * Eigen::Vector3d::UnitZ()).isApprox(Eigen::Vector3d(0, 0, 1), 1e-12));  // down
}

TEST(RoundTrip, LevelNoseNorthAbovePadIsIdentity) {
  // Matches the landing_core Task 3 convention: pad yaw 0, level drone, PX4 yaw 0
  // (Gazebo yaw +90 deg) -> R_MS = I, and 1 m sensor height -> p_MS = (0, -1, 0).
  Eigen::Isometry3d T_W_pad = Eigen::Isometry3d::Identity();
  T_W_pad.translation() = Eigen::Vector3d(2, 3, 0.04);
  Eigen::Isometry3d T_W_body = Eigen::Isometry3d::Identity();
  T_W_body.linear() = enuFlu(0, 0, M_PI / 2).toRotationMatrix();
  T_W_body.translation() = Eigen::Vector3d(2, 3, 0.04 + 1.0 + 0.127);
  const Eigen::Isometry3d T_M_S =
      kipa_sim::truthToSensorPose(T_W_body, T_W_pad, landing_core::vendorR_BS(), Eigen::Vector3d(0, 0, 0.127));
  EXPECT_TRUE(T_M_S.linear().isApprox(Eigen::Matrix3d::Identity(), 1e-12)) << T_M_S.linear();
  EXPECT_TRUE(T_M_S.translation().isApprox(Eigen::Vector3d(0, -1, 0), 1e-12)) << T_M_S.translation().transpose();
}

TEST(RoundTrip, PadRecoveredFromFakePose) {
  std::mt19937 g(2026);
  const landing_core::MountConfig mount = simMount();
  int with_pose = 0;
  for (int k = 0; k < 200; ++k) {
    const Case c = randomCase(g);
    const Eigen::Isometry3d T_M_S = kipa_sim::truthToSensorPose(c.T_W_body, c.T_W_pad, mount.R_BS, mount.t_BS);
    const Eigen::Quaterniond q_NB = kipa_sim::nedFromFluEnu(c.q_W_FLU);
    const Eigen::Vector3d r_true =
        R_NED_ENU() * (c.T_W_pad.translation() - c.T_W_body.translation());

    // (a) the chain itself, for every case
    landing_core::PoseSample direct;
    direct.p_MS = T_M_S.translation();
    direct.q_MS = Eigen::Quaterniond(T_M_S.linear());
    ASSERT_LT((landing_core::padRelNed(direct, mount, q_NB) - r_true).norm(), 1e-6) << "case " << k;

    // (b) through the sensor model's output, when it produces a pose
    kipa_sim::SensorModel model{noiseOff()};
    const kipa_sim::Frame f = model.step(kipa_sim::Truth{0.0, T_M_S});
    if (!f.pose) continue;
    ++with_pose;
    landing_core::PoseSample s;
    s.p_MS = f.pose->p;
    s.q_MS = f.pose->q;
    EXPECT_LT((landing_core::padRelNed(s, mount, q_NB) - r_true).norm(), 1e-6) << "case " << k;
  }
  EXPECT_GE(with_pose, 50) << "too few cases with the pad in view to mean anything";
}

TEST(RoundTrip, BearingPointsAtHomingBeacon) {
  std::mt19937 g(77);
  const landing_core::MountConfig mount = simMount();
  const kipa_sim::Beacon b1668 = [] {
    for (const auto& b : kipa_sim::defaultBeacons())
      if (b.id == 1668) return b;
    throw std::runtime_error("no 1668");
  }();
  int checked = 0;
  for (int k = 0; k < 200; ++k) {
    const Case c = randomCase(g);
    const Eigen::Isometry3d T_M_S = kipa_sim::truthToSensorPose(c.T_W_body, c.T_W_pad, mount.R_BS, mount.t_BS);
    kipa_sim::SensorModel model{noiseOff()};
    const kipa_sim::Frame f = model.step(kipa_sim::Truth{0.0, T_M_S});
    for (const auto& a : f.angles) {
      if (a.id != 1668) continue;
      ++checked;
      const landing_core::BearingSample bs{0.0, a.id, a.x_angle, a.z_angle};
      const Eigen::Vector3d ray = landing_core::bearingRayNed(bs, mount, kipa_sim::nedFromFluEnu(c.q_W_FLU));
      // True direction sensor -> 1668, in NED.
      Eigen::Isometry3d T_padlink_M = Eigen::Isometry3d::Identity();
      T_padlink_M.linear() = kipa_sim::R_padlink_M();
      const Eigen::Vector3d p1668_W = c.T_W_pad * (T_padlink_M * b1668.p_M);
      Eigen::Isometry3d T_FLU_FRD = Eigen::Isometry3d::Identity();
      T_FLU_FRD.linear() = Eigen::Vector3d(1, -1, -1).asDiagonal();
      const Eigen::Vector3d pS_W = (c.T_W_body * T_FLU_FRD * mount.t_BS);
      const Eigen::Vector3d dir = (R_NED_ENU() * (p1668_W - pS_W)).normalized();
      EXPECT_LT(std::acos(std::clamp(ray.dot(dir), -1.0, 1.0)), 1e-6) << "case " << k;
    }
  }
  EXPECT_GE(checked, 50);
}

TEST(RoundTrip, FakeMountMatchesLandingCore) {
  // fake_kipa_node (kipa_sim::vendorMount) and the controller (landing_core::vendorR_BS)
  // each hold a copy of the vendor mount; a change to one alone would let the sim and the
  // controller disagree about the sensor axes.
  EXPECT_TRUE(kipa_sim::vendorMount() == landing_core::vendorR_BS());
}

TEST(FakeThroughGate, HomingFloorNeedsScaledGate) {
  // Final review #1: at the 5 m homing floor the fake's healthy poses (reported sigma 7.8 cm
  // since Task 9's measured sigma table; 6.25 cm before) never pass a fixed 5 cm gate, so
  // HOMING could never reach TRACK. With sigma_pos_rel_per_m = 0.03 (limit 15 cm at 5 m)
  // they pass.
  auto acceptedFraction = [](double rel) {
    kipa_sim::SensorModelConfig c;
    c.degrade_rate_per_s = 0.0;
    kipa_sim::SensorModel model{c};
    landing_core::GateConfig gc;
    gc.sigma_pos_rel_per_m = rel;
    landing_core::MeasurementGate gate{gc};
    int n = 0, accepted = 0;
    for (int i = 0; i < 380; ++i) {
      kipa_sim::Truth tr;
      tr.t = i / 380.0;
      tr.T_M_S.translation() = Eigen::Vector3d(0, -5.0, 0);  // 5 m above the pad, looking down
      const kipa_sim::Frame f = model.step(tr);
      if (!f.pose) continue;
      ++n;
      landing_core::PoseSample s;
      s.t = f.t;
      s.p_MS = f.pose->p;
      s.q_MS = f.pose->q;
      s.var_pos = f.pose->var_pos;
      s.var_att = f.pose->var_att;
      accepted += gate.evaluate(s, f.t, std::nullopt, true) == landing_core::Verdict::Accept;
    }
    EXPECT_GT(n, 370) << "the fake should produce a pose almost every frame at 5 m";
    return n > 0 ? static_cast<double>(accepted) / n : 0.0;
  };
  EXPECT_EQ(acceptedFraction(0.0), 0.0);
  EXPECT_GE(acceptedFraction(0.03), 0.99);
}
