#!/usr/bin/env python3
"""check_reposition.py — does PX4 behave as the GPS approach design assumes?

The design (docs/superpowers/specs/2026-12-23-gps-approach-design.md, section 4) comes from reading
PX4's source. This flies each assumption once: PX4 only, our landing node is not involved. Run it as
the pilot of session.sh, see README.md. PX4 needs MIS_TAKEOFF_ALT=10 and GF_MAX_HOR_DIST=80.

Exit code 0: every check passed.
"""
import math
import os
import sys

import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ros2_ws', 'src', 'landing_bringup', 'scripts'))
sys.dont_write_bytecode = True
from test_pilot import command_fields  # noqa: E402

HOLD, OFFBOARD = 4, 14
NAN = math.nan
EARTH_RADIUS_M = 6371000.0  # PX4's
IDS = {'timestamp': 0, 'target_system': 1, 'target_component': 1, 'source_system': 1, 'source_component': 1,
       'from_external': True}


class Checker(Node):
    def __init__(self):
        super().__init__('check_reposition', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.status = self.lpos = None
        self.t_status, self.longest_gap, self.modes, self.acks = None, 0.0, set(), []
        self.top_speed, self.streaming, self.hold_at = 0.0, False, None
        self.failed = 0
        qos = qos_profile_sensor_data
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, qos)
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack',
                                 lambda m: self.acks.append((m.command, m.result)), qos)
        self.pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.pub_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.create_timer(0.02, self.stream)

    # ---- PX4 in and out
    def on_status(self, m):
        t = self.now()
        if self.t_status is not None:
            self.longest_gap = max(self.longest_gap, t - self.t_status)
        self.status, self.t_status = m, t
        self.modes.add(m.nav_state)

    def on_lpos(self, m):
        self.lpos = m
        self.top_speed = max(self.top_speed, self.speed())

    def stream(self):
        if self.streaming:
            self.pub_mode.publish(OffboardControlMode(timestamp=0, position=True))
            self.pub_sp.publish(TrajectorySetpoint(timestamp=0, position=self.hold_at, velocity=[NAN] * 3,
                                                   acceleration=[NAN] * 3, jerk=[NAN] * 3, yaw=NAN, yawspeed=NAN))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def speed(self):
        return math.hypot(self.lpos.vx, self.lpos.vy)

    def away(self, north, east):
        return math.hypot(self.lpos.x - north, self.lpos.y - east)

    # ---- actions
    def wait(self, seconds, until=lambda: False):
        """Let the flight go on; True as soon as `until` holds."""
        t0 = self.now()
        while self.now() < t0 + seconds:
            rclpy.spin_once(self, timeout_sec=0.1)
            if until():
                return True
        return False

    def send(self, **fields):
        self.pub.publish(VehicleCommand(**{**IDS, **fields}))

    def fly_to(self, north, east):
        p = self.lpos
        self.send(command=192, param1=3.0, param2=1.0, param3=NAN, param4=NAN,
                  param5=p.ref_lat + math.degrees(north / EARTH_RADIUS_M),
                  param6=p.ref_lon + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(p.ref_lat)))),
                  param7=p.ref_alt - p.z)

    def repeat(self, name, until, timeout_s=60.0):
        """PX4 may refuse a command once (height estimate not stable yet): send it every second."""
        t0 = self.now()
        while self.now() < t0 + timeout_s:
            self.pub.publish(VehicleCommand(**command_fields(name)))
            if self.wait(1.0, until):
                return
        sys.exit(f'check_reposition: gave up at "{name}"')

    def check(self, name, ok, numbers):
        self.failed += not ok
        print(f"{'PASS' if ok else 'FAIL'} {name}: {numbers}", flush=True)

    # ---- the flight
    def fly(self):
        while not (self.status and self.lpos and self.lpos.xy_global and self.status.pre_flight_checks_pass):
            rclpy.spin_once(self, timeout_sec=0.5)
        self.repeat('arm', lambda: self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.repeat('takeoff', lambda: self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF)
        if not self.wait(60.0, lambda: self.status.nav_state == HOLD):
            sys.exit('check_reposition: take-off did not end in Hold')
        self.wait(3.0)
        n0, e0 = self.lpos.x, self.lpos.y
        print(f'hovering in Hold at {-self.lpos.z:.2f} m, eph {self.lpos.eph:.2f} m, epv {self.lpos.epv:.2f} m', flush=True)

        self.modes, self.top_speed, t0, z0 = set(), 0.0, self.now(), self.lpos.z
        self.fly_to(n0 + 40.0, e0)
        there = self.wait(25.0, lambda: self.away(n0 + 40.0, e0) < 1.0)
        self.check('fly_to', there and 2.5 <= self.top_speed <= 3.3 and self.modes <= {HOLD},
                   f'{self.away(n0 + 40.0, e0):.2f} m from the target after {self.now() - t0:.1f} s, top speed '
                   f'{self.top_speed:.2f} m/s, height change {z0 - self.lpos.z:+.2f} m, modes {sorted(self.modes)}')
        self.wait(4.0)

        self.fly_to(n0, e0)
        self.wait(4.0)
        self.send(command=176, param1=1.0, param2=4.0, param3=3.0)  # "Hold", as makeSetModeHold()
        self.wait(3.0)
        self.check('hold_does_not_stop', self.speed() > 2.0, f'{self.speed():.2f} m/s 3 s after requesting Hold')

        self.send(command=192, param1=NAN, param2=1.0, param3=NAN, param4=NAN, param5=NAN, param6=NAN, param7=NAN)
        self.wait(4.0)
        self.check('pause_stops', self.speed() < 0.3 and self.away(n0, e0) > 5.0,
                   f'{self.speed():.2f} m/s 4 s later, still {self.away(n0, e0):.1f} m from the target')

        self.acks.clear()
        n, e = self.lpos.x, self.lpos.y
        self.fly_to(n0 + 200.0, e0)
        self.wait(4.0)
        self.check('geofence_is_silent', (192, 0) in self.acks and self.away(n, e) < 1.0,
                   f'acks (command, result) {self.acks}, moved {self.away(n, e):.2f} m')

        self.hold_at, self.streaming = [self.lpos.x, self.lpos.y, self.lpos.z], True
        self.wait(1.0)
        t0 = self.now()
        self.pub.publish(VehicleCommand(**command_fields('offboard')))
        ok = self.wait(2.0, lambda: self.status.nav_state == OFFBOARD)
        self.check('offboard_from_hold', ok, f'nav_state {self.status.nav_state} after {self.now() - t0:.2f} s')
        self.check('status_rate', self.longest_gap < 1.0, f'longest gap between two status messages {self.longest_gap:.2f} s')


def main():
    rclpy.init()
    checker = Checker()
    checker.fly()
    print(f'check_reposition: {checker.failed} checks failed', flush=True)
    return 1 if checker.failed else 0


if __name__ == '__main__':
    sys.exit(main())
