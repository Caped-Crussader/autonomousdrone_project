// kipa_sim csv export — see csv_export.hpp.
#include "kipa_sim/csv_export.hpp"

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace kipa_sim {

namespace {
std::ofstream openWithHeader(const std::filesystem::path& p, const char* header) {
  std::ofstream os(p);
  if (!os) throw std::runtime_error("CsvExporter: cannot open " + p.string());
  os << header << '\n';
  return os;
}
}  // namespace

CsvExporter::CsvExporter(std::string dir) {
  std::filesystem::create_directories(dir);
  const std::filesystem::path d(dir);
  pose_ = openWithHeader(d / "pose_6dof.csv", "idx,valid,x,y,z,qw,qx,qy,qz,var_x,var_y,var_z,var_h,var_p,var_r");
  angles_ = openWithHeader(d / "relative_angles.csv",
                           "frame_idx,beacon_id,x_angle_rad,z_angle_rad,x_angle_deg,z_angle_deg,intensity,width");
  fov_ = openWithHeader(d / "fov_report.csv", "idx,beacon_id,sensor_count");
}

void CsvExporter::write(const Frame& f) {
  // Default stream formatting = 6 significant digits, like the vendor export.
  if (f.pose) {
    const PoseOut& p = *f.pose;
    pose_ << f.seq << ",1," << p.p.x() << ',' << p.p.y() << ',' << p.p.z() << ',' << p.q.w() << ',' << p.q.x()
          << ',' << p.q.y() << ',' << p.q.z() << ',' << p.var_pos.x() << ',' << p.var_pos.y() << ','
          << p.var_pos.z() << ',' << p.var_att.x() << ',' << p.var_att.y() << ',' << p.var_att.z() << '\n';
  }
  for (const AngleOut& a : f.angles) {
    angles_ << f.seq << ',' << a.id << ',' << a.x_angle << ',' << a.z_angle << ',' << a.x_angle * 180.0 / M_PI
            << ',' << a.z_angle * 180.0 / M_PI << ',' << a.intensity << ',' << a.width << '\n';
  }
  for (const auto& [id, count] : f.fov) fov_ << f.seq << ',' << id << ',' << static_cast<int>(count) << '\n';
}

}  // namespace kipa_sim
