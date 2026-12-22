#!/usr/bin/env python3
"""fly_pattern.py — fly the x500 through a waypoint pattern in PX4 Offboard *position* mode.

A headless stand-in for hand-flying with QGC (plan Task 9): Step 2's open-loop sensor checks
and Step 4's fidelity flight. It is NOT the landing controller (that is landing_offboard).

    ros2 run kipa_sim fly_pattern.py --pattern step2 --log segments.csv \
        --ros-args -p use_sim_time:=true

Waypoints are (north, east, SENSOR height above the pad top), relative to the pad centre.
They are placed with Gazebo ground truth (/sim/truth/drone_odom), like a pilot who can see
the pad: PX4's own height estimate in SITL starts ~1.8 m off and only converges in the first
~20 s of flight (measured 2026-12-21), so start-relative targets land at the wrong height.
Each tick the script estimates offset = PX4 local position - truth sensor position (NED,
relative to the pad), low-pass filtered, and sends setpoint = target + offset. The setpoint
moves along each segment at --speed m/s, then holds for the waypoint's hold time. At the end
the drone lands (NAV_LAND) and disarms.

Every /fmu/in message has timestamp = 0 (PX4 stamps on receipt; plan Global Constraints).
Needs, as in every sim run: NAV_DLL_ACT = 0 (set at runtime) and COM_RCL_EXCEPT = 4.
"""
import argparse
import csv
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

NAV_OFFBOARD = 14
ARMED = 2
CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
CMD_NAV_LAND = 21

# (name, north, east, sensor height, hold seconds) relative to the pad centre.
PATTERNS = {
    # Task 9 Step 2: hover ~1 m over the pad; 1 m north; 1 m east; back; altitude sweep to 7 m.
    'step2': [
        ('climb', 0.0, 0.0, 1.0, 3.0),
        ('hover_1m', 0.0, 0.0, 1.0, 20.0),
        ('north_1m', 1.0, 0.0, 1.0, 10.0),
        ('east_1m', 0.0, 1.0, 1.0, 10.0),
        ('back', 0.0, 0.0, 1.0, 3.0),
        ('sweep_up', 0.0, 0.0, 7.0, 3.0),
        ('sweep_down', 0.0, 0.0, 1.0, 2.0),
    ],
    # Task 9 Step 4: ~100 s of motion over the pad at sensor heights 0.7-3 m (a stand-in for
    # 60 s of hand-flying). Lateral offsets give the 1668 triangulation ray diversity.
    'fidelity': [
        ('h0.7', 0.0, 0.0, 0.7, 4.0),
        ('h0.7_n', 0.3, 0.0, 0.7, 2.0),
        ('h0.7_e', 0.0, 0.3, 0.7, 2.0),
        ('h1.0_s', -0.4, 0.0, 1.0, 2.0),
        ('h1.0_w', 0.0, -0.4, 1.0, 2.0),
        ('h1.5_ne', 0.5, 0.5, 1.5, 2.0),
        ('h1.5_sw', -0.5, -0.5, 1.5, 2.0),
        ('h2.0_nw', 0.6, -0.6, 2.0, 2.0),
        ('h2.0_se', -0.6, 0.6, 2.0, 2.0),
        ('h2.5_n', 0.8, 0.0, 2.5, 2.0),
        ('h2.5_s', -0.8, 0.0, 2.5, 2.0),
        ('h3.0_e', 0.0, 1.0, 3.0, 2.0),
        ('h3.0_w', 0.0, -1.0, 3.0, 2.0),
        ('h2.2_c', 0.0, 0.0, 2.2, 3.0),
        ('h1.2_n', 0.4, 0.2, 1.2, 2.0),
        ('h0.8_c', 0.0, 0.0, 0.8, 3.0),
    ],
}


def quat_rotate(q, v):
    """Rotate v by unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


class Flier(Node):
    def __init__(self, args):
        super().__init__('fly_pattern')
        self.args = args
        self.wps = PATTERNS[args.pattern]
        self.pad = tuple(float(v) for v in args.pad.split())
        self.pub_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, args.truth_topic, self.on_truth, qos_profile_sensor_data)
        self.status = self.lpos = self.truth = None
        self.offset = None   # PX4 local (body) - truth sensor-rel-pad, NED, filtered
        self.yaw = 0.0
        self.phase = 'wait'
        self.t_phase = 0.0
        self.t_cmd = -1e9
        self.target = None   # current target: sensor rel pad, NED (n, e, d)
        self.wp_i = -1
        self.seg_from = self.seg_to = None
        self.seg_t0 = self.seg_len = self.wp_t0 = 0.0
        self.hold_until = None
        self.done = self.ok = False
        self.rows = []       # (name, t_start, t_end) per waypoint, sim time
        self.t_last = None
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz

    # ------------------------------------------------------------------ io
    def on_status(self, m):
        self.status = m

    def on_lpos(self, m):
        self.lpos = m

    def on_truth(self, m):
        self.truth = m

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sensor_rel_pad_ned(self):
        """Truth sensor position relative to the pad centre, NED (from model-frame odometry)."""
        p, q = self.truth.pose.pose.position, self.truth.pose.pose.orientation
        a = self.args
        dx, dy, dz = quat_rotate((q.w, q.x, q.y, q.z), (0.0, 0.0, a.base_above_model - a.sensor_below_base))
        sx, sy, sz = p.x + dx, p.y + dy, p.z + dz            # world ENU
        return (sy - self.pad[1], sx - self.pad[0], -(sz - self.pad[2]))

    def update_offset(self, t):
        lp = self.lpos
        s = self.sensor_rel_pad_ned()
        raw = (lp.x - s[0], lp.y - s[1], lp.z - s[2])
        if self.offset is None:
            self.offset = raw
        else:
            dt = 0.05 if self.t_last is None else max(0.0, min(0.5, t - self.t_last))
            k = dt / (1.0 + dt)   # ~1 s time constant
            self.offset = tuple(o + k * (r - o) for o, r in zip(self.offset, raw))
        self.t_last = t

    def command(self, cmd, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp = 0
        m.command = cmd
        m.param1, m.param2 = float(p1), float(p2)
        m.target_system = m.target_component = m.source_system = m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def stream(self):
        mode = OffboardControlMode()
        mode.timestamp = 0
        mode.position = True
        self.pub_mode.publish(mode)
        sp = TrajectorySetpoint()
        sp.timestamp = 0
        sp.position = [float(t + o) for t, o in zip(self.target, self.offset)]
        nan = float('nan')
        sp.velocity = [nan, nan, nan]
        sp.acceleration = [nan, nan, nan]
        sp.jerk = [nan, nan, nan]
        sp.yaw = float(self.yaw)
        sp.yawspeed = nan
        self.pub_sp.publish(sp)

    # ------------------------------------------------------------------ state machine
    def tick(self):
        t = self.now_s()
        if self.lpos is None or self.status is None or self.truth is None:
            return
        self.update_offset(t)
        if self.phase == 'wait':
            if not (self.lpos.xy_valid and self.lpos.z_valid):
                return
            self.yaw = self.lpos.heading
            self.target = self.sensor_rel_pad_ned()
            self.get_logger().info(f'start: sensor rel pad N {self.target[0]:+.2f} E {self.target[1]:+.2f} '
                                   f'h {-self.target[2]:.2f} m; heading {math.degrees(self.yaw):.1f} deg')
            self.phase, self.t_phase = 'prestream', t
        if self.phase in ('prestream', 'engage', 'fly'):
            self.stream()
        if self.phase == 'prestream' and t - self.t_phase > 1.5:
            self.phase, self.t_phase = 'engage', t
        if self.phase == 'engage':
            st = self.status
            if st.nav_state == NAV_OFFBOARD and st.arming_state == ARMED:
                self.get_logger().info('Offboard + armed')
                self.phase = 'fly'
                self.next_wp(t)
            elif t - self.t_cmd > 1.0:
                self.command(CMD_DO_SET_MODE, 1, 6)   # custom main mode 6 = OFFBOARD
                self.command(CMD_ARM_DISARM, 1)
                self.t_cmd = t
            if t - self.t_phase > 20.0:
                self.fail('could not engage Offboard + arm in 20 s (NAV_DLL_ACT 0? COM_RCL_EXCEPT 4?)')
        elif self.phase == 'fly':
            self.fly(t)
        elif self.phase == 'land':
            if self.status.arming_state != ARMED:
                self.get_logger().info('landed and disarmed')
                self.ok = self.done = True
            elif t - self.t_phase > 60.0:
                self.fail('not disarmed 60 s after NAV_LAND')

    def next_wp(self, t):
        if self.wp_i >= 0:
            self.rows.append((self.wps[self.wp_i][0], self.wp_t0, t))
        self.wp_i += 1
        if self.wp_i >= len(self.wps):
            self.get_logger().info('pattern done: NAV_LAND')
            self.command(CMD_NAV_LAND)
            self.phase, self.t_phase = 'land', t
            return
        name, n, e, h, _ = self.wps[self.wp_i]
        self.seg_from = self.target
        self.seg_to = (n, e, -h)
        self.seg_len = math.dist(self.seg_from, self.seg_to)
        self.seg_t0 = self.wp_t0 = t
        self.hold_until = None
        self.get_logger().info(f'waypoint {self.wp_i} {name}: N {n:+.2f} E {e:+.2f} h_sensor {h:.2f}')

    def fly(self, t):
        dur = self.seg_len / self.args.speed if self.seg_len > 1e-6 else 0.0
        u = 1.0 if dur == 0.0 else min(1.0, (t - self.seg_t0) / dur)
        self.target = tuple(a + u * (b - a) for a, b in zip(self.seg_from, self.seg_to))
        if u < 1.0:
            return
        if self.hold_until is None:
            err = math.dist(self.sensor_rel_pad_ned(), self.seg_to)
            if err < 0.10 or t - self.seg_t0 > dur + 15.0:
                self.hold_until = t + self.wps[self.wp_i][4]
            return
        if t >= self.hold_until:
            self.next_wp(t)

    def fail(self, why):
        self.get_logger().error(why)
        self.done = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pattern', choices=sorted(PATTERNS), default='step2')
    ap.add_argument('--pad', default='0 0 0.15', help='pad top-centre "x y z" in the Gazebo world [m]')
    ap.add_argument('--truth-topic', default='/sim/truth/drone_odom')
    ap.add_argument('--base-above-model', type=float, default=0.24, help='x500 base_link above the model frame [m]')
    ap.add_argument('--sensor-below-base', type=float, default=0.127, help='sensor below base_link (t_BS z) [m]')
    ap.add_argument('--speed', type=float, default=0.5, help='setpoint speed along segments [m/s]')
    ap.add_argument('--log', default='', help='write waypoint segment times (sim time) to this CSV')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Flier(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    if args.log:
        with open(args.log, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['segment', 't_start', 't_end'])
            w.writerows(node.rows)
    ok = node.ok
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
