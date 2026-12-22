// fake_kipa_node (plan Task 9): Gazebo ground truth -> Kipa-shaped messages on the same
// /falcon/* topics and types as the real falcon_driver.
//
// All logic lives in kipa_sim::FakeKipa (ROS-free, unit-tested in test_fake_kipa). This node
// only converts messages:
//   /sim/truth/drone_odom (nav_msgs/Odometry, model-frame world pose, ~250 Hz sim time)
//     -> frames on the 1/380 s grid, stamped with their own (sim) time
//   /falcon/pose6dof, /falcon/relative_angles, /falcon/fov_report   (SensorData, depth 50)
//   /falcon/heartbeat 1 Hz, /falcon/status on lock/loss transitions  (reliable)
//   /kipa_sim/fault_active (std_msgs/Bool, on change, transient local) — evaluator only
//   service /kipa_sim/inject_fault (falcon_interfaces/srv/InjectFault)
// Parameters are read once at start-up and are read-only; an unknown name is an error.
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <falcon_interfaces/msg/field_of_view_report.hpp>
#include <falcon_interfaces/msg/heartbeat.hpp>
#include <falcon_interfaces/msg/pose6_dof.hpp>
#include <falcon_interfaces/msg/relative_angle_collection.hpp>
#include <falcon_interfaces/msg/status_message.hpp>
#include <falcon_interfaces/srv/inject_fault.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>

#include "kipa_sim/csv_export.hpp"
#include "kipa_sim/fake_kipa_core.hpp"
#include "kipa_sim/sensor_model.hpp"

// The ROS-free model duplicates the InjectFault kinds; they must match the service definition.
static_assert(kipa_sim::kFaultDegrade == falcon_interfaces::srv::InjectFault::Request::DEGRADE,
              "kipa_sim::kFaultDegrade must equal InjectFault.srv DEGRADE");
static_assert(kipa_sim::kFaultDropout == falcon_interfaces::srv::InjectFault::Request::DROPOUT,
              "kipa_sim::kFaultDropout must equal InjectFault.srv DROPOUT");

namespace {

using falcon_interfaces::msg::FieldOfViewReport;
using falcon_interfaces::msg::Heartbeat;
using falcon_interfaces::msg::Pose6Dof;
using falcon_interfaces::msg::RelativeAngle;
using falcon_interfaces::msg::RelativeAngleCollection;
using falcon_interfaces::msg::StatusMessage;
using falcon_interfaces::srv::InjectFault;

// Status codes copied from the real sensor (Raw/raw_csv/status_messages.csv).
constexpr uint8_t kLayer = 4;
constexpr uint8_t kSevLost = 2, kSevLocked = 3;
constexpr uint16_t kCodeLost = 73, kCodeLocked = 18;

Eigen::Isometry3d toIso(const geometry_msgs::msg::Pose& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                   .normalized()
                   .toRotationMatrix();
  return T;
}

// SDF/Gazebo pose "x y z roll pitch yaw": R = Rz(yaw) Ry(pitch) Rx(roll).
Eigen::Isometry3d fromXyzRpy(const std::vector<double>& v) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(v[0], v[1], v[2]);
  T.linear() = (Eigen::AngleAxisd(v[5], Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(v[4], Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(v[3], Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  return T;
}

Eigen::Vector3d vec3(const std::vector<double>& v) { return Eigen::Vector3d(v[0], v[1], v[2]); }

builtin_interfaces::msg::Time stampOf(double t) {
  builtin_interfaces::msg::Time s;
  const int64_t ns = static_cast<int64_t>(std::llround(t * 1e9));
  s.sec = static_cast<int32_t>(ns / 1000000000LL);
  s.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return s;
}

const char* kindName(uint8_t k) {
  return k == kipa_sim::kFaultDegrade ? "DEGRADE" : (k == kipa_sim::kFaultDropout ? "DROPOUT" : "?");
}

class FakeKipaNode : public rclcpp::Node {
 public:
  FakeKipaNode() : rclcpp::Node("fake_kipa_node"), fk_(loadConfig()) {
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(50);
    pub_pose_ = create_publisher<Pose6Dof>("/falcon/pose6dof", sensor_qos);
    pub_angles_ = create_publisher<RelativeAngleCollection>("/falcon/relative_angles", sensor_qos);
    pub_fov_ = create_publisher<FieldOfViewReport>("/falcon/fov_report", sensor_qos);
    pub_heartbeat_ = create_publisher<Heartbeat>("/falcon/heartbeat", rclcpp::QoS(10).reliable());
    pub_status_ = create_publisher<StatusMessage>("/falcon/status", rclcpp::QoS(50).reliable());
    pub_fault_ = create_publisher<std_msgs::msg::Bool>("/kipa_sim/fault_active",
                                                       rclcpp::QoS(1).reliable().transient_local());
    publishFaultActive(false);

    sub_drone_ = create_subscription<nav_msgs::msg::Odometry>(
        "/sim/truth/drone_odom", rclcpp::SensorDataQoS().keep_last(50),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onDroneOdom(*m); });
    if (fk_.config().pad_moving) {
      sub_pad_ = create_subscription<nav_msgs::msg::Odometry>(
          "/sim/truth/pad_odom", rclcpp::SensorDataQoS().keep_last(50),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            fk_.onPadOdom(rclcpp::Time(m->header.stamp).seconds(), toIso(m->pose.pose));
          });
    }
    srv_ = create_service<InjectFault>(
        "/kipa_sim/inject_fault", [this](const InjectFault::Request::SharedPtr req, InjectFault::Response::SharedPtr res) {
          res->accepted = fk_.injectFault(req->kind, req->duration_s, req->jump_m);
          RCLCPP_INFO(get_logger(), "inject_fault kind=%u (%s) duration=%.3f s jump=%.3f m -> %s", req->kind,
                      kindName(req->kind), req->duration_s, req->jump_m, res->accepted ? "accepted" : "REFUSED");
        });
    heartbeat_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publishHeartbeat(); });

    const std::string csv_dir = get_parameter("csv_dir").as_string();
    if (!csv_dir.empty()) {
      csv_ = std::make_unique<kipa_sim::CsvExporter>(csv_dir);
      RCLCPP_INFO(get_logger(), "writing vendor-format CSVs to %s", csv_dir.c_str());
    }
    const auto& c = fk_.config();
    RCLCPP_INFO(get_logger(),
                "fake Kipa: %.0f Hz, latency %.4f s, pad %s at (%.3f, %.3f, %.3f), base_link_in_model (%.3f, %.3f, "
                "%.3f), t_BS (%.3f, %.3f, %.3f), %zu beacons, %zu scheduled faults",
                c.sensor.frame_rate_hz, c.sensor.latency_s, c.pad_moving ? "MOVING (pad odometry)" : "static",
                c.T_W_pad.translation().x(), c.T_W_pad.translation().y(), c.T_W_pad.translation().z(),
                c.base_link_in_model.x(), c.base_link_in_model.y(), c.base_link_in_model.z(), c.t_BS.x(), c.t_BS.y(),
                c.t_BS.z(), c.sensor.beacons.size(), c.fault_schedule.size() / 3);
  }

 private:
  // Declare a read-only parameter whose default is `def`, and return its value.
  template <class T>
  T param(const std::string& name, const T& def) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;  // read once: a later `ros2 param set` must fail, not do nothing
    return declare_parameter<T>(name, def, d);
  }

  void refuseUnknownParameters() {
    std::string unknown;
    for (const auto& [name, value] : get_node_parameters_interface()->get_parameter_overrides())
      if (!has_parameter(name) && name.rfind("qos_overrides.", 0) != 0) unknown += " " + name;
    if (!unknown.empty())
      throw std::invalid_argument("fake_kipa_node: unknown parameter(s), check the spelling:" + unknown);
  }

  kipa_sim::FakeKipaConfig loadConfig() {
    kipa_sim::FakeKipaConfig c;
    kipa_sim::SensorModelConfig& s = c.sensor;
    auto num = [this](const std::string& name, double& v) { v = param<double>(name, v); };
    num("fov_nominal_deg", s.fov_nominal_deg);
    num("fov_max_deg", s.fov_max_deg);
    num("small_min_m", s.small_min_m);
    num("small_max_m", s.small_max_m);
    num("outdoor_scale", s.outdoor_scale);
    num("small_emit_deg", s.small_emit_deg);
    num("hp_min_m", s.hp_min_m);
    num("hp_max_m", s.hp_max_m);
    num("outdoor_scale_1668", s.outdoor_scale_1668);
    num("hp_emit_deg", s.hp_emit_deg);
    num("frame_rate_hz", s.frame_rate_hz);
    num("latency_s", s.latency_s);
    num("bias_tau_s", s.bias_tau_s);
    num("jitter_pos_m", s.jitter_pos_m);
    num("att_bias_deg", s.att_bias_deg);
    num("att_jitter_deg", s.att_jitter_deg);
    num("angle_noise_rad", s.angle_noise_rad);
    num("pos_bias_scale", s.pos_bias_scale);
    num("relocalize_s", s.relocalize_s);
    num("degrade_rate_per_s", s.degrade_rate_per_s);
    s.seed = static_cast<uint32_t>(param<int64_t>("seed", s.seed));
    s.sigma_table_d_m = param<std::vector<double>>("sigma_table_d_m", s.sigma_table_d_m);
    s.sigma_table_m = param<std::vector<double>>("sigma_table_m", s.sigma_table_m);
    const std::string beacons_file = param<std::string>("beacons_file", "");
    if (!beacons_file.empty()) s.beacons = kipa_sim::loadBeaconsYaml(beacons_file);

    auto arr = [this](const std::string& name, std::vector<double> def, std::size_t n) {
      std::vector<double> v = param<std::vector<double>>(name, def);
      if (v.size() != n) throw std::invalid_argument(name + ": expected " + std::to_string(n) + " numbers");
      return v;
    };
    c.base_link_in_model = vec3(arr("base_link_in_model", {0.0, 0.0, 0.24}, 3));
    c.t_BS = vec3(arr("mount_t_BS", {0.0, 0.0, 0.127}, 3));
    c.T_W_pad = fromXyzRpy(arr("pad_pose", {0.0, 0.0, 0.15, 0.0, 0.0, 0.0}, 6));
    c.pad_moving = param<bool>("pad_moving", false);
    c.fault_schedule = param<std::vector<double>>("fault_schedule", {});
    c.max_frames_per_odom = static_cast<int>(param<int64_t>("max_frames_per_odom", c.max_frames_per_odom));
    param<std::string>("csv_dir", "");
    refuseUnknownParameters();
    return c;
  }

  void onDroneOdom(const nav_msgs::msg::Odometry& m) {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    const kipa_sim::FakeKipa::Output out = fk_.onDroneOdom(t, toIso(m.pose.pose));
    for (const kipa_sim::FaultEvent& e : out.faults) {
      if (e.accepted) {
        RCLCPP_INFO(get_logger(), "fault_schedule: %s (%.2f s) fired at sensor height %.3f m", kindName(e.fault.kind),
                    e.fault.duration_s, e.h_sensor_m);
      } else {
        RCLCPP_WARN(get_logger(), "fault_schedule: %s at sensor height %.3f m REFUSED by the model (no 6DOF or busy)",
                    kindName(e.fault.kind), e.h_sensor_m);
      }
    }
    for (const kipa_sim::Frame& f : out.frames) publishFrame(f);
    if (!out.frames.empty()) seen_frame_ = true;
    const bool active = fk_.faultActive();
    if (active != fault_active_) publishFaultActive(active);
  }

  void publishFrame(const kipa_sim::Frame& f) {
    const builtin_interfaces::msg::Time stamp = stampOf(f.t);
    if (f.pose) {
      Pose6Dof p;
      p.header.stamp = stamp;
      p.header.frame_id = "pad_map";
      p.seq = f.seq;
      p.valid = true;  // like the real sensor: never false
      p.x = f.pose->p.x();
      p.y = f.pose->p.y();
      p.z = f.pose->p.z();
      p.qw = f.pose->q.w();
      p.qx = f.pose->q.x();
      p.qy = f.pose->q.y();
      p.qz = f.pose->q.z();
      p.var_x = static_cast<float>(f.pose->var_pos.x());
      p.var_y = static_cast<float>(f.pose->var_pos.y());
      p.var_z = static_cast<float>(f.pose->var_pos.z());
      p.var_h = static_cast<float>(f.pose->var_att.x());
      p.var_p = static_cast<float>(f.pose->var_att.y());
      p.var_r = static_cast<float>(f.pose->var_att.z());
      pub_pose_->publish(p);
    }
    if (!f.angles.empty()) {
      RelativeAngleCollection rc;
      rc.header.stamp = stamp;
      rc.header.frame_id = "kipa_sensor";
      rc.seq = f.seq;
      rc.angles.reserve(f.angles.size());
      for (const kipa_sim::AngleOut& a : f.angles) {
        RelativeAngle r;
        r.id = a.id;
        r.x_angle = a.x_angle;
        r.z_angle = a.z_angle;
        r.intensity = a.intensity;
        r.width = a.width;
        rc.angles.push_back(r);
      }
      pub_angles_->publish(rc);
    }
    if (!f.fov.empty()) {
      FieldOfViewReport fr;
      fr.header.stamp = stamp;
      fr.header.frame_id = "kipa_sensor";
      fr.seq = f.seq;
      for (const auto& [id, count] : f.fov) {
        fr.beacon_ids.push_back(id);
        fr.sensor_counts.push_back(count);
      }
      pub_fov_->publish(fr);
    }
    // Lock / loss transitions, worded and coded like the real sensor.
    const bool locked = f.pose.has_value();
    if (locked != locked_) {
      if (locked || was_locked_) publishStatus(locked, stamp);
      locked_ = locked;
      was_locked_ = was_locked_ || locked;
    }
    if (csv_) csv_->write(f);
  }

  void publishStatus(bool locked, const builtin_interfaces::msg::Time& stamp) {
    StatusMessage s;
    s.header.stamp = stamp;
    s.layer = kLayer;
    s.severity = locked ? kSevLocked : kSevLost;
    s.event_code = locked ? kCodeLocked : kCodeLost;
    s.message = locked ? "Locked on position" : "Lost tracking, attempting to relocalize";
    pub_status_->publish(s);
  }

  void publishHeartbeat() {
    Heartbeat h;
    h.header.stamp = now();
    h.sensor_communication_ok = true;
    h.tracking_state = seen_frame_ ? Heartbeat::RUNNING : Heartbeat::INITIALIZING;
    pub_heartbeat_->publish(h);
  }

  void publishFaultActive(bool active) {
    std_msgs::msg::Bool b;
    b.data = active;
    pub_fault_->publish(b);
    fault_active_ = active;
  }

  kipa_sim::FakeKipa fk_;
  std::unique_ptr<kipa_sim::CsvExporter> csv_;
  bool locked_ = false, was_locked_ = false, seen_frame_ = false, fault_active_ = false;

  rclcpp::Publisher<Pose6Dof>::SharedPtr pub_pose_;
  rclcpp::Publisher<RelativeAngleCollection>::SharedPtr pub_angles_;
  rclcpp::Publisher<FieldOfViewReport>::SharedPtr pub_fov_;
  rclcpp::Publisher<Heartbeat>::SharedPtr pub_heartbeat_;
  rclcpp::Publisher<StatusMessage>::SharedPtr pub_status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_fault_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_drone_, sub_pad_;
  rclcpp::Service<InjectFault>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<FakeKipaNode>());
  } catch (const std::exception& e) {  // e.g. a misspelt parameter: say so and stop, no core dump
    RCLCPP_FATAL(rclcpp::get_logger("fake_kipa_node"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
