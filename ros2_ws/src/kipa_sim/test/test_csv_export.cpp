// CsvExporter tests (plan Task 7 Step 5): fake-sensor output must be readable by the same
// tools/falcon_log_analysis scripts that read Raw/raw_csv, so the headers are byte-identical
// to the real recording's (copied here; Raw/ is git-ignored).
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <unistd.h>
#include <fstream>
#include <string>
#include <vector>

#include "kipa_sim/csv_export.hpp"

namespace fs = std::filesystem;

namespace {

std::vector<std::string> lines(const fs::path& p) {
  std::ifstream in(p);
  std::vector<std::string> out;
  for (std::string l; std::getline(in, l);) out.push_back(l);
  return out;
}

kipa_sim::Frame sampleFrame() {
  kipa_sim::Frame f;
  f.t = 1.0;
  f.seq = 42;
  kipa_sim::PoseOut p;
  p.p = Eigen::Vector3d(-0.20639, -0.930496, -0.551834);
  p.q = Eigen::Quaterniond(1, 0, 0, 0);
  p.var_pos = Eigen::Vector3d(320.0 / 65536, 65.0 / 65536, 77.0 / 65536);
  p.var_att = Eigen::Vector3d(3.0 / 65536, 3.0 / 65536, 2.0 / 65536);
  f.pose = p;
  f.angles.push_back({1677, 0.339844, -0.774323, 6.45003, 0.0406036});
  f.fov.push_back({1677, 1});
  f.fov.push_back({1671, 3});
  return f;
}

}  // namespace

TEST(CsvExport, HeadersMatchRealLog) {
  const fs::path dir = fs::temp_directory_path() / ("kipa_csv_test_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  {
    kipa_sim::CsvExporter ex(dir.string());
    ex.write(sampleFrame());
  }
  const auto pose = lines(dir / "pose_6dof.csv");
  const auto ang = lines(dir / "relative_angles.csv");
  const auto fov = lines(dir / "fov_report.csv");
  ASSERT_EQ(pose.size(), 2u);
  EXPECT_EQ(pose[0], "idx,valid,x,y,z,qw,qx,qy,qz,var_x,var_y,var_z,var_h,var_p,var_r");
  EXPECT_EQ(ang[0], "frame_idx,beacon_id,x_angle_rad,z_angle_rad,x_angle_deg,z_angle_deg,intensity,width");
  EXPECT_EQ(fov[0], "idx,beacon_id,sensor_count");
  // Same number formatting as the vendor CSV export (6 significant digits).
  EXPECT_EQ(pose[1], "42,1,-0.20639,-0.930496,-0.551834,1,0,0,0,0.00488281,0.000991821,0.00117493,4.57764e-05,4.57764e-05,3.05176e-05");
  ASSERT_EQ(ang.size(), 2u);
  EXPECT_EQ(ang[1], "42,1677,0.339844,-0.774323,19.4716,-44.3654,6.45003,0.0406036");
  ASSERT_EQ(fov.size(), 3u);
  EXPECT_EQ(fov[1], "42,1677,1");
  EXPECT_EQ(fov[2], "42,1671,3");
  fs::remove_all(dir);
}

TEST(CsvExport, FrameWithoutPoseWritesNoPoseRow) {
  const fs::path dir = fs::temp_directory_path() / ("kipa_csv_test2_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  {
    kipa_sim::CsvExporter ex(dir.string());
    kipa_sim::Frame f = sampleFrame();
    f.pose.reset();
    ex.write(f);
  }
  EXPECT_EQ(lines(dir / "pose_6dof.csv").size(), 1u);  // header only: the sensor emitted nothing
  EXPECT_EQ(lines(dir / "relative_angles.csv").size(), 2u);
  fs::remove_all(dir);
}
