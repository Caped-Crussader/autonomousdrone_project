// landing_offboard_node (plan Task 10): approach A, PX4 Offboard velocity setpoints.
//
// A thin ROS 2 wrapper. All logic is in LandingController (ROS-free, test_landing_controller),
// and the PX4 messages come from px4_io (test_px4_io). This file only converts messages:
//   in:  /falcon/pose6dof, /falcon/relative_angles             (SensorDataQoS)
//        /fmu/out/vehicle_status_v1, vehicle_local_position_v1,
//        vehicle_attitude, vehicle_land_detected,
//        position_setpoint_triplet                              (SensorDataQoS)
//        PX4 data are stamped on receipt (now()); their own timestamps use another clock.
//   out: /fmu/in/offboard_control_mode + /fmu/in/trajectory_setpoint every tick (50 Hz, ROS
//        clock: sim time in SITL), in every state; /fmu/in/vehicle_command for PX4 Hold /
//        disarm; /landing/state (on change, transient local); /landing/pad_rel (50 Hz, NED).
//   GPS approach: the service /landing/start_approach (std_srvs/Trigger) starts it, or refuses and
//        says why; /landing/approach_state (on change, transient local) is FLY_TO_PAD, HANDOVER,
//        OFF, "OFF: <why it ended>" or "OFF: refused: <why>"; its commands go to
//        /fmu/in/vehicle_command, too.
// Parameters: every GateConfig / EstimatorConfig / FsmConfig field under its own name, plus
// the wrapper's (see ControllerConfig), normally from landing_bringup/config/landing.yaml.
// They are read once at start-up and are read-only; an unknown name (a typo in the YAML) is
// an error, not a silently ignored setting.
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <falcon_interfaces/msg/pose6_dof.hpp>
#include <falcon_interfaces/msg/relative_angle_collection.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/position_setpoint_triplet.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "landing_controller.hpp"
#include "px4_io.hpp"

namespace {

using landing_core::ApproachCommand;
using landing_core::ApproachState;
using landing_core::Command;
using landing_offboard::ControllerConfig;
using landing_offboard::LandingController;
using landing_offboard::TickOutput;

class LandingOffboardNode : public rclcpp::Node {
 public:
  LandingOffboardNode() : rclcpp::Node("landing_offboard_node"), ctrl_(loadConfig()) {
    const auto sensor_qos = rclcpp::SensorDataQoS();
    sub_pose_ = create_subscription<falcon_interfaces::msg::Pose6Dof>(
        "/falcon/pose6dof", rclcpp::SensorDataQoS().keep_last(50), [this](falcon_interfaces::msg::Pose6Dof::ConstSharedPtr m) {
          landing_core::PoseSample s;
          s.t = rclcpp::Time(m->header.stamp).seconds();
          s.p_MS = Eigen::Vector3d(m->x, m->y, m->z);
          s.q_MS = Eigen::Quaterniond(m->qw, m->qx, m->qy, m->qz);
          s.var_pos = Eigen::Vector3d(m->var_x, m->var_y, m->var_z);
          s.var_att = Eigen::Vector3d(m->var_h, m->var_p, m->var_r);
          ctrl_.onPose(nowS(), s);
        });
    sub_angles_ = create_subscription<falcon_interfaces::msg::RelativeAngleCollection>(
        "/falcon/relative_angles", rclcpp::SensorDataQoS().keep_last(50),
        [this](falcon_interfaces::msg::RelativeAngleCollection::ConstSharedPtr m) {
          const double t = rclcpp::Time(m->header.stamp).seconds();
          const double now = nowS();
          for (const auto& a : m->angles) {
            landing_core::BearingSample b;
            b.t = t;
            b.id = a.id;
            b.x_angle = a.x_angle;
            b.z_angle = a.z_angle;
            ctrl_.onBearing(now, b);  // ignores ids other than bearing_id
          }
        });
    sub_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status_v1", sensor_qos, [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr m) {
          ctrl_.onVehicleStatus(m->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED,
                                m->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD,
                                landing_offboard::inHold(*m));
          nav_state_ = m->nav_state;
        });
    sub_target_ = create_subscription<px4_msgs::msg::PositionSetpointTriplet>(
        "/fmu/out/position_setpoint_triplet", sensor_qos,
        [this](px4_msgs::msg::PositionSetpointTriplet::ConstSharedPtr m) {
          if (const auto target = landing_offboard::px4Target(*m)) ctrl_.onPx4Target(*target);
        });
    sub_lpos_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position_v1", sensor_qos,
        [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr m) {
          landing_offboard::LocalPosition lp;
          lp.p_N = Eigen::Vector3d(m->x, m->y, m->z);
          lp.v_N = Eigen::Vector3d(m->vx, m->vy, m->vz);
          lp.xy_valid = m->xy_valid;
          lp.z_valid = m->z_valid;
          lp.v_xy_valid = m->v_xy_valid;
          lp.v_z_valid = m->v_z_valid;
          lp.vxy_reset_counter = m->vxy_reset_counter;
          lp.vz_reset_counter = m->vz_reset_counter;
          lp.xy_reset_counter = m->xy_reset_counter;
          lp.z_reset_counter = m->z_reset_counter;
          lp.heading_reset_counter = m->heading_reset_counter;
          lp.delta_xy = Eigen::Vector2d(m->delta_xy[0], m->delta_xy[1]);
          lp.delta_z = m->delta_z;
          lp.delta_heading = m->delta_heading;
          lp.heading = m->heading;
          lp.xy_global = m->xy_global;
          lp.z_global = m->z_global;
          lp.dead_reckoning = m->dead_reckoning;
          lp.ref_lat_deg = m->ref_lat;
          lp.ref_lon_deg = m->ref_lon;
          lp.ref_alt_m = m->ref_alt;
          lp.eph_m = m->eph;
          ctrl_.onLocalPosition(nowS(), lp);
        });
    sub_att_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
        "/fmu/out/vehicle_attitude", sensor_qos, [this](px4_msgs::msg::VehicleAttitude::ConstSharedPtr m) {
          ctrl_.onAttitude(nowS(), Eigen::Quaterniond(m->q[0], m->q[1], m->q[2], m->q[3]));  // FRD -> NED, w x y z
        });
    sub_land_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", sensor_qos,
        [this](px4_msgs::msg::VehicleLandDetected::ConstSharedPtr m) { ctrl_.onLandDetected(m->landed); });

    pub_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
    pub_sp_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
    pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
    pub_state_ = create_publisher<std_msgs::msg::String>("/landing/state", rclcpp::QoS(1).reliable().transient_local());
    pub_rel_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/landing/pad_rel", 10);
    publishState(ctrl_.state());
    pub_approach_ =
        create_publisher<std_msgs::msg::String>("/landing/approach_state", rclcpp::QoS(1).reliable().transient_local());
    publishApproach(landing_core::toString(ctrl_.approachState()));
    srv_approach_ = create_service<std_srvs::srv::Trigger>(
        "/landing/start_approach", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                                          std_srvs::srv::Trigger::Response::SharedPtr r) { onStartApproach(*r); });

    double hz = 50.0;
    param("control_rate_hz", hz);
    refuseUnknownParameters();
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::duration<double>(1.0 / hz), [this] { onTick(); });
    stats_timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::seconds(2), [this] { logStats(); });

    const ControllerConfig& c = ctrl_.config();
    RCLCPP_INFO(get_logger(),
                "landing_offboard: %.0f Hz; gate sigma_pos max(%.3f m, %.3f*d), stale %.3f s, lost %.2f s; "
                "homing floor %.2f m, commit %.2f m; descent_fresh %.3f s; latency %.4f s; t_BS (%.3f %.3f %.3f); "
                "bearing %u every %.3f s; pad %.3f m below %s until 6DOF",
                hz, c.gate.sigma_pos_max_m, c.gate.sigma_pos_rel_per_m, c.gate.stale_s, c.gate.lost_s,
                c.fsm.homing_floor_m, c.fsm.commit_height_m, c.fsm.descent_fresh_s, c.sensor_latency_s,
                c.mount.t_BS.x(), c.mount.t_BS.y(), c.mount.t_BS.z(), c.bearing_id, c.bearing_min_interval_s,
                c.pad_below_home_m, c.pad_altitude_from_home ? "home" : "the EKF origin");
    RCLCPP_INFO(get_logger(), "GPS approach: pad at %.8f, %.8f%s; %.1f m above it at %.1f m/s, up to %.0f m away",
                c.approach.pad_lat_deg, c.approach.pad_lon_deg,
                c.approach.pad_lat_deg == 0.0 && c.approach.pad_lon_deg == 0.0 ? " (not set: no approach)" : "",
                c.approach.approach_height_m, c.approach.approach_speed_m_s, c.approach.approach_max_distance_m);
  }

 private:
  double nowS() { return now().seconds(); }

  // Declare a read-only parameter whose default is the current value of v, and read it into v.
  template <class T>
  void param(const std::string& name, T& v) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;  // read once: a later `ros2 param set` must fail, not do nothing
    v = declare_parameter<T>(name, v, d);
  }

  void refuseUnknownParameters() {
    std::string unknown;
    for (const auto& [name, value] : get_node_parameters_interface()->get_parameter_overrides())
      if (!has_parameter(name) && name.rfind("qos_overrides.", 0) != 0) unknown += " " + name;
    if (!unknown.empty())
      throw std::invalid_argument("landing_offboard_node: unknown parameter(s), check the spelling:" + unknown);
  }

  ControllerConfig loadConfig() {
    ControllerConfig c;
    auto num = [this](const std::string& n, double& v) { param(n, v); };
    auto integer = [this](const std::string& n, int& v) {
      int64_t i = v;
      param(n, i);
      v = static_cast<int>(i);
    };
    auto vec3 = [this](const std::string& n, Eigen::Vector3d& v) {
      std::vector<double> a{v.x(), v.y(), v.z()};
      param(n, a);
      if (a.size() != 3) throw std::invalid_argument(n + ": expected 3 numbers");
      v = Eigen::Vector3d(a[0], a[1], a[2]);
    };
    // GateConfig (process.md §6)
    num("stale_s", c.gate.stale_s);
    num("sigma_pos_max_m", c.gate.sigma_pos_max_m);
    num("sigma_pos_rel_per_m", c.gate.sigma_pos_rel_per_m);
    num("sigma_att_max_deg", c.gate.sigma_att_max_deg);
    integer("freeze_count", c.gate.freeze_count);
    integer("settle_count", c.gate.settle_count);
    num("gap_s", c.gate.gap_s);
    num("lost_s", c.gate.lost_s);
    num("chi2_gate", c.gate.chi2_gate);
    integer("drift_reinit_count", c.gate.drift_reinit_count);
    // EstimatorConfig (process.md §7)
    param("moving_pad", c.estimator.moving_pad);
    num("accel_noise", c.estimator.accel_noise);
    num("drone_vel_noise", c.estimator.drone_vel_noise);
    num("meas_floor_m", c.estimator.meas_floor_m);
    num("bearing_sigma_rel", c.estimator.bearing_sigma_rel);
    num("bearing_sigma_abs_m", c.estimator.bearing_sigma_abs_m);
    num("init_vel_sigma", c.estimator.init_vel_sigma);
    num("reset_vel_inflation", c.estimator.reset_vel_inflation);
    // FsmConfig (process.md §8)
    num("homing_floor_m", c.fsm.homing_floor_m);
    num("homing_floor_timeout_s", c.fsm.homing_floor_timeout_s);
    num("commit_height_m", c.fsm.commit_height_m);
    num("commit_exy_m", c.fsm.commit_exy_m);
    num("commit_vrel_m_s", c.fsm.commit_vrel_m_s);
    num("cone_min_m", c.fsm.cone_min_m);
    num("cone_slope", c.fsm.cone_slope);
    num("search_timeout_s", c.fsm.search_timeout_s);
    num("bearing_lost_s", c.fsm.bearing_lost_s);
    num("recover_timeout_s", c.fsm.recover_timeout_s);
    num("recover_climb_m_s", c.fsm.recover_climb_m_s);
    num("commit_descent_m_s", c.fsm.commit_descent_m_s);
    num("homing_descent_max_m_s", c.fsm.homing_descent_max_m_s);
    num("track_descent_max_m_s", c.fsm.track_descent_max_m_s);
    num("track_descent_min_m_s", c.fsm.track_descent_min_m_s);
    num("kp", c.fsm.kp);
    num("ki", c.fsm.ki);
    num("i_limit", c.fsm.i_limit);
    num("vrel_max_m_s", c.fsm.vrel_max_m_s);
    num("estimate_fresh_s", c.fsm.estimate_fresh_s);
    num("descent_fresh_s", c.fsm.descent_fresh_s);
    num("track_descent_vrel_max_m_s", c.fsm.track_descent_vrel_max_m_s);
    num("commit_abort_exy_m", c.fsm.commit_abort_exy_m);
    num("commit_abort_min_h_m", c.fsm.commit_abort_min_h_m);
    // ApproachConfig (docs/superpowers/specs/2026-12-23-gps-approach-design.md)
    num("pad_lat_deg", c.approach.pad_lat_deg);
    num("pad_lon_deg", c.approach.pad_lon_deg);
    num("approach_height_m", c.approach.approach_height_m);
    num("approach_speed_m_s", c.approach.approach_speed_m_s);
    num("approach_max_distance_m", c.approach.approach_max_distance_m);
    num("approach_min_height_m", c.approach.approach_min_height_m);
    num("approach_eph_max_m", c.approach.approach_eph_max_m);
    num("arrival_radius_m", c.approach.arrival_radius_m);
    num("arrival_height_tol_m", c.approach.arrival_height_tol_m);
    num("arrival_speed_m_s", c.approach.arrival_speed_m_s);
    num("arrival_hold_s", c.approach.arrival_hold_s);
    num("progress_min_m", c.approach.progress_min_m);
    num("progress_timeout_s", c.approach.progress_timeout_s);
    num("approach_timeout_s", c.approach.approach_timeout_s);
    num("handover_timeout_s", c.approach.handover_timeout_s);
    param("approach_auto_offboard", c.approach.approach_auto_offboard);
    num("px4_stale_s", c.px4_stale_s);
    // Wrapper
    vec3("mount_t_BS", c.mount.t_BS);
    num("sensor_latency_s", c.sensor_latency_s);
    int64_t bearing_id = c.bearing_id;
    param("bearing_id", bearing_id);
    c.bearing_id = static_cast<uint32_t>(bearing_id);
    vec3("beacon_1668_M", c.beacon_M);
    num("bearing_min_interval_s", c.bearing_min_interval_s);
    num("bearing_fresh_s", c.bearing_fresh_s);
    param("pad_altitude_from_home", c.pad_altitude_from_home);
    num("pad_below_home_m", c.pad_below_home_m);
    num("command_repeat_s", c.command_repeat_s);
    num("clock_back_tolerance_s", c.clock_back_tolerance_s);
    return c;
  }

  void onStartApproach(std_srvs::srv::Trigger::Response& r) {
    const std::string refused = ctrl_.startApproach(nowS());
    r.success = refused.empty();
    r.message = refused.empty() ? "started; follow /landing/approach_state" : refused;
    RCLCPP_INFO(get_logger(), "start_approach: %s", refused.empty() ? "started" : ("refused: " + refused).c_str());
    // While an approach is running, its state stays on the topic.
    if (!refused.empty() && ctrl_.approachState() == ApproachState::OFF) publishApproach("OFF: refused: " + refused);
  }

  void sendApproachCommand(const ApproachCommand& a) {
    switch (a.kind) {
      case ApproachCommand::Kind::FlyTo:
        pub_cmd_->publish(landing_offboard::makeFlyTo(a.lat_deg, a.lon_deg, a.alt_amsl_m, a.speed_m_s));
        RCLCPP_INFO(get_logger(), "approach command: FlyTo %.8f, %.8f, %.1f m above sea level, %.1f m/s", a.lat_deg,
                    a.lon_deg, a.alt_amsl_m, a.speed_m_s);
        break;
      case ApproachCommand::Kind::Stop:
        pub_cmd_->publish(landing_offboard::makeStop());
        RCLCPP_INFO(get_logger(), "approach command: Stop");
        break;
      case ApproachCommand::Kind::RequestOffboard:
        pub_cmd_->publish(landing_offboard::makeRequestOffboard());
        RCLCPP_INFO(get_logger(), "approach command: SET_MODE OFFBOARD");
        break;
    }
  }

  void onTick() {
    const TickOutput o = ctrl_.tick(nowS());
    if (o.state_changed) {
      publishState(o.state);
      RCLCPP_INFO(get_logger(), "state -> %s  (r_N %s [%.3f %.3f %.3f], h_sensor %.3f, nav_state %u)",
                  landing_core::toString(o.state), o.r_valid ? "valid" : "invalid", o.r_N.x(), o.r_N.y(), o.r_N.z(),
                  o.r_N.z() - ctrl_.config().mount.t_BS.z(), nav_state_);
    }
    if (o.hold_valid) {
      pub_mode_->publish(landing_offboard::makeOffboardMode(o.velocity ? Command::Kind::Velocity
                                                                       : Command::Kind::HoldPosition));
      pub_sp_->publish(o.velocity ? landing_offboard::makeVelocitySetpoint(o.velocity_N, static_cast<float>(o.yaw))
                                  : landing_offboard::makeHoldSetpoint(o.hold_N, static_cast<float>(o.yaw)));
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no valid PX4 local position yet: not streaming setpoints");
    }
    if (o.vehicle_command) {
      const bool hold = *o.vehicle_command == Command::Kind::SetModeHold;
      pub_cmd_->publish(hold ? landing_offboard::makeSetModeHold() : landing_offboard::makeDisarm());
      RCLCPP_INFO(get_logger(), "vehicle_command: %s", hold ? "SET_MODE AUTO_LOITER (PX4 Hold)" : "DISARM");
    }
    if (o.approach_command) sendApproachCommand(*o.approach_command);
    if (o.approach_changed) {
      std::string text = landing_core::toString(o.approach_state);
      if (!o.approach_reason.empty()) text += ": " + o.approach_reason;
      publishApproach(text);
      RCLCPP_INFO(get_logger(), "approach -> %s  (nav_state %u)", text.c_str(), nav_state_);
    }
    geometry_msgs::msg::Vector3Stamped rel;
    rel.header.stamp = now();
    rel.header.frame_id = "ned_pad_minus_body";
    const double nan = std::numeric_limits<double>::quiet_NaN();
    rel.vector.x = o.r_valid ? o.r_N.x() : nan;
    rel.vector.y = o.r_valid ? o.r_N.y() : nan;
    rel.vector.z = o.r_valid ? o.r_N.z() : nan;
    pub_rel_->publish(rel);
  }

  void publishState(landing_core::State s) {
    std_msgs::msg::String m;
    m.data = landing_core::toString(s);
    pub_state_->publish(m);
  }

  void publishApproach(const std::string& text) {
    std_msgs::msg::String m;
    m.data = text;
    pub_approach_->publish(m);
  }

  void logStats() {
    const auto& s = ctrl_.stats();
    RCLCPP_INFO(get_logger(),
                "%s | poses %d (no PX4 data %d) accept %d stale %d var %d frozen %d settle %d innov %d reinit %d | "
                "bearings %d accepted %d fused %d rejected %d | resets %d clock %d",
                landing_core::toString(ctrl_.state()), s.poses, s.poses_no_pixhawk_data, s.verdicts[0], s.verdicts[1],
                s.verdicts[2], s.verdicts[3], s.verdicts[4], s.verdicts[5], s.verdicts[6], s.bearings,
                s.bearings_accepted, s.bearings_fused, s.bearings_rejected, s.estimator_resets, s.clock_resets);
  }

  LandingController ctrl_;
  uint8_t nav_state_ = 0;
  rclcpp::Subscription<falcon_interfaces::msg::Pose6Dof>::SharedPtr sub_pose_;
  rclcpp::Subscription<falcon_interfaces::msg::RelativeAngleCollection>::SharedPtr sub_angles_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<px4_msgs::msg::PositionSetpointTriplet>::SharedPtr sub_target_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_lpos_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr sub_att_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr sub_land_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_sp_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_, pub_approach_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pub_rel_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_approach_;
  rclcpp::TimerBase::SharedPtr timer_, stats_timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<LandingOffboardNode>());
  } catch (const std::exception& e) {  // e.g. a misspelt parameter: say so and stop, no core dump
    RCLCPP_FATAL(rclcpp::get_logger("landing_offboard_node"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
