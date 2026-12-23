#!/usr/bin/env python3
"""check_approach_override.py — does the landing node keep out of the way during a GPS approach?

The scenarios S7a-e test a change of PX4's mode. This flies the cases in which PX4 stays in Hold, so that
the mode alone does not show that somebody else is in charge: Pause in QGC right after the start and just
before the pad, and a failsafe, for which PX4 holds 5 s before it returns. Run it as the pilot of
session.sh, with the landing node as EXTRA_CMD, see README.md. The pad must be 25 m from the drone.

Exit code 0: every check passed.
"""
import math
import os
import subprocess
import sys

import rclpy
from px4_msgs.msg import PositionSetpointTriplet, VehicleCommand
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.dont_write_bytecode = True
from check_reposition import EARTH_RADIUS_M, HOLD, NAN, OFFBOARD, Checker  # noqa: E402

RETURN = 5
PAD_LAT_LON = 15.42734419, 73.9815321  # the default pad: the origin of our worlds
PX4_PARAM = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser('~/Code/PX4-Autopilot')),
                         'build', 'px4_sitl_default', 'bin', 'px4-param')


class Override(Checker):
    def __init__(self):
        super().__init__()
        self.approach, self.seen, self.mine = '', 0, 0
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/landing/approach_state', self.on_approach, latched)
        self.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', self.on_command, 50)
        self.target = None  # where PX4 is flying to
        self.create_subscription(PositionSetpointTriplet, '/fmu/out/position_setpoint_triplet', self.on_target,
                                 qos_profile_sensor_data)
        self.client = self.create_client(Trigger, '/landing/start_approach')

    def on_approach(self, m):
        self.approach = m.data
        print(f'    approach -> {m.data}', flush=True)

    def on_target(self, m):
        if m.current.valid:
            self.target = m.current.lat, m.current.lon

    def on_command(self, _):
        self.seen += 1

    def send(self, **fields):
        self.mine += 1
        super().send(**fields)

    def theirs(self):
        """PX4 commands of the landing node so far (we hear our own, too)."""
        return self.seen - self.mine

    def start(self):
        future = self.client.call_async(Trigger.Request())
        self.wait(5.0, future.done)
        return future.result()

    def pause(self):  # what QGC's Pause sends
        self.send(command=192, param1=NAN, param2=1.0, param3=NAN, param4=NAN, param5=NAN, param6=NAN, param7=NAN)

    def to_pad(self):
        p = self.lpos
        north = math.radians(PAD_LAT_LON[0] - p.ref_lat) * EARTH_RADIUS_M
        east = math.radians(PAD_LAT_LON[1] - p.ref_lon) * EARTH_RADIUS_M * math.cos(math.radians(p.ref_lat))
        return self.away(north, east)

    def check_pause(self, name, when):
        """Start, pause as soon as `when` holds, then watch for longer than progress_timeout_s (5 s)."""
        self.start()
        reached = self.wait(30.0, when) and self.target == PAD_LAT_LON
        d, v = self.to_pad(), self.speed()
        self.pause()
        self.wait(0.5)
        commands, self.modes, noticed = self.theirs(), set(), self.approach
        self.wait(6.5)
        self.check(name, reached and noticed.startswith('OFF: ') and 'another target' in noticed
                   and self.theirs() == commands and self.modes == {HOLD} and self.target != PAD_LAT_LON,
                   f'paused {d:.2f} m from the pad at {v:.1f} m/s; 0.5 s later "{noticed}"; then in 6.5 s '
                   f'{self.theirs() - commands} commands from our node, modes {sorted(self.modes)}, PX4 flies to '
                   f'{"the pad" if self.target == PAD_LAT_LON else "the pause point"}, {self.to_pad():.1f} m from the pad')

    def fly(self):
        while not (self.status and self.lpos and self.lpos.xy_global and self.status.pre_flight_checks_pass):
            rclpy.spin_once(self, timeout_sec=0.5)
        self.repeat('arm', lambda: self.status.arming_state == self.status.ARMING_STATE_ARMED)
        self.repeat('takeoff', lambda: self.status.nav_state == self.status.NAVIGATION_STATE_AUTO_TAKEOFF)
        if not self.wait(60.0, lambda: self.status.nav_state == HOLD):
            sys.exit('check_approach_override: take-off did not end in Hold')
        self.wait(2.0)
        self.mine = self.seen  # arm and take-off were ours

        d0 = self.to_pad()
        print(f'hovering in Hold, {d0:.1f} m from the pad', flush=True)
        self.check_pause('pause_right_after_the_start', lambda: self.to_pad() < d0 - 0.3)

        # Without a ground station, NAV_DLL_ACT = 2 is a failsafe: hold for COM_FAIL_ACT_T, then Return.
        self.start()
        self.wait(2.0)
        subprocess.run([PX4_PARAM, 'set', 'NAV_DLL_ACT', '2'], capture_output=True, check=True)
        self.modes = set()
        failsafe = self.wait(5.0, lambda: self.status.failsafe)
        t0, mode = self.now(), self.status.nav_state
        self.wait(0.5)
        commands, noticed, refused = self.theirs(), self.approach, self.start()
        returned = self.wait(8.0, lambda: self.status.nav_state == RETURN)
        self.check('failsafe_is_not_cancelled', failsafe and mode == HOLD and 'failsafe' in noticed and returned
                   and not refused.success and self.theirs() == commands,
                   f'failsafe in mode {mode}; 0.5 s later "{noticed}"; a new start: "{refused.message}"; mode '
                   f'{self.status.nav_state} after {self.now() - t0:.1f} s, {self.theirs() - commands} commands from our node')
        subprocess.run([PX4_PARAM, 'set', 'NAV_DLL_ACT', '0'], capture_output=True, check=True)
        self.wait(5.0, lambda: not self.status.failsafe)
        self.send(command=176, param1=1.0, param2=4.0, param3=3.0)  # Hold
        self.wait(5.0, lambda: self.status.nav_state == HOLD and not self.status.failsafe)
        self.wait(2.0)

        self.check_pause('pause_just_before_the_pad', lambda: self.to_pad() < 0.8)

        started = self.start()
        ok = self.wait(10.0, lambda: self.status.nav_state == OFFBOARD)
        self.check('a_new_start_still_lands', started.success and ok, f'"{started.message}"; mode {self.status.nav_state}')


def main():
    rclpy.init()
    checker = Override()
    checker.fly()
    print(f'check_approach_override: {checker.failed} checks failed', flush=True)
    return 1 if checker.failed else 0


if __name__ == '__main__':
    sys.exit(main())
