// landing_core/types.hpp — plain data types shared by the landing library.
//
// Frames (process.md §5):
//   M  pad map: origin at pad centre, beacons in the x–z plane, +y into the pad.
//   S  sensor:  +x right, +y boresight, +z = x × y.
//   B  body:    PX4 FRD.
//   N  local:   PX4 local NED.
// All vectors are Eigen double. Times are ROS-clock seconds, stamped on receipt.
#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace landing_core {

// One Pose6Dof sample: the sensor pose in the pad map (T_M<-S) and its reported variances.
struct PoseSample {
  double t = 0.0;
  Eigen::Vector3d p_MS = Eigen::Vector3d::Zero();           // sensor position in M [m]
  Eigen::Quaterniond q_MS = Eigen::Quaterniond::Identity();  // R_MS: S -> M
  Eigen::Vector3d var_pos = Eigen::Vector3d::Zero();        // var_x, var_y, var_z [m^2], M axes
  Eigen::Vector3d var_att = Eigen::Vector3d::Zero();        // var_h, var_p, var_r [rad^2]
};

// One relative-angle sample of a beacon (in practice the 1668 homing LED).
struct BearingSample {
  double t = 0.0;
  uint32_t id = 0;
  double x_angle = 0.0;  // rad; ray in S proportional to (tan x_angle, 1, tan z_angle)
  double z_angle = 0.0;
};

// Sensor mount on the airframe.
struct MountConfig {
  Eigen::Matrix3d R_BS = Eigen::Matrix3d::Identity();  // S -> B (FRD)
  Eigen::Vector3d t_BS = Eigen::Vector3d::Zero();       // sensor optical centre in B [m]
};

}  // namespace landing_core
