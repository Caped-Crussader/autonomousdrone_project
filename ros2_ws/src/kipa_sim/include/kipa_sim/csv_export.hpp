// kipa_sim/csv_export.hpp — write fake-sensor frames in the vendor CSV format, so the
// tools/falcon_log_analysis scripts run unchanged on simulated data (plan Task 7/9).
//
// Files (headers byte-compatible with Raw/raw_csv):
//   pose_6dof.csv        idx,valid,x,y,z,qw,qx,qy,qz,var_x,var_y,var_z,var_h,var_p,var_r
//   relative_angles.csv  frame_idx,beacon_id,x_angle_rad,z_angle_rad,x_angle_deg,z_angle_deg,intensity,width
//   fov_report.csv       idx,beacon_id,sensor_count
// idx = Frame::seq; valid = 1 always (as on the real sensor). Numbers use 6 significant
// digits, like the vendor export. A frame without a pose writes no pose row.
#pragma once

#include <fstream>
#include <string>

#include "kipa_sim/sensor_model.hpp"

namespace kipa_sim {

class CsvExporter {
 public:
  explicit CsvExporter(std::string dir);  // creates dir if needed; throws if it cannot
  void write(const Frame& f);

 private:
  std::ofstream pose_, angles_, fov_;
};

}  // namespace kipa_sim
