// TimeBuffer tests (plan Task 3). Samples are stamped on receipt in ROS time and
// looked up at another message's stamp, so interpolation and range rules matter.
#include <gtest/gtest.h>

#include <cmath>

#include "landing_core/time_buffer.hpp"

using landing_core::TimeBuffer;

TEST(TimeBuffer, LinearInterp) {
  TimeBuffer<Eigen::Vector3d> b(10.0);
  b.push(0.0, Eigen::Vector3d(0, 0, 0));
  b.push(1.0, Eigen::Vector3d(2, 0, 0));
  const auto v = b.at(0.25);
  ASSERT_TRUE(v.has_value());
  EXPECT_NEAR(v->x(), 0.5, 1e-12);
  EXPECT_NEAR(v->y(), 0.0, 1e-12);
  EXPECT_NEAR(v->z(), 0.0, 1e-12);
}

TEST(TimeBuffer, Slerp) {
  TimeBuffer<Eigen::Quaterniond> b(10.0);
  b.push(0.0, Eigen::Quaterniond::Identity());
  b.push(1.0, Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ())));
  const auto q = b.at(0.5);
  ASSERT_TRUE(q.has_value());
  const Eigen::Quaterniond expected(Eigen::AngleAxisd(M_PI / 4, Eigen::Vector3d::UnitZ()));
  EXPECT_LT(q->angularDistance(expected), 1e-9);
}

TEST(TimeBuffer, OutOfRange) {
  TimeBuffer<Eigen::Vector3d> b(10.0);
  b.push(0.0, Eigen::Vector3d(0, 0, 0));
  b.push(1.0, Eigen::Vector3d(2, 0, 0));
  EXPECT_FALSE(b.at(-0.1).has_value());
  const auto v = b.at(1.01);  // within newest + 0.02: returns the newest value
  ASSERT_TRUE(v.has_value());
  EXPECT_NEAR(v->x(), 2.0, 1e-12);
  EXPECT_FALSE(b.at(1.03).has_value());  // beyond newest + 0.02
}

TEST(TimeBuffer, Evicts) {
  TimeBuffer<Eigen::Vector3d> b(2.0);
  for (int i = 0; i <= 10; ++i) b.push(static_cast<double>(i), Eigen::Vector3d(i, 0, 0));
  EXPECT_FALSE(b.at(7.0).has_value());
  EXPECT_TRUE(b.at(9.5).has_value());
}

TEST(TimeBuffer, LatestAndEmpty) {
  TimeBuffer<Eigen::Vector3d> b(2.0);
  EXPECT_FALSE(b.latest().has_value());
  EXPECT_FALSE(b.at(0.0).has_value());
  b.push(3.0, Eigen::Vector3d(1, 2, 3));
  ASSERT_TRUE(b.latest().has_value());
  EXPECT_NEAR(b.latest()->z(), 3.0, 1e-12);
  // A single sample answers exactly at its own stamp (and up to +0.02 s).
  ASSERT_TRUE(b.at(3.0).has_value());
}
