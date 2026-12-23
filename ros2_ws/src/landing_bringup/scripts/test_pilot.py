#!/usr/bin/env python3
"""test_pilot.py — the automatic stand-in for the pilot with QGroundControl (plan Task 12).

    ros2 run landing_bringup test_pilot.py --takeoff-alt-m 10 [--approach]

Waits until PX4 is ready, arms, takes off, and switches to Offboard at takeoff-alt-m - 0.5 m. From
there the landing node flies. (It is a tool for tests, not a test itself; its own test is
test/test_test_pilot.py.)

With --approach it waits for the end of the take-off (PX4 is then in Hold) and calls
/landing/start_approach instead: the landing node flies to the pad and switches to Offboard itself.
Before that it waits until PX4's height agrees with the simulation's true height. In SITL it can still
be 2 m wrong when the climb ends, and PX4's own data do not show it: the hover may look steady.
A refused start is printed with its reason, and tried again.

PX4 climbs to MIS_TAKEOFF_ALT, which must be set to the same altitude: run_scenario.py does that,
or put PX4_PARAM_MIS_TAKEOFF_ALT=10 in front of start_px4.sh. Its climb ends up to 1.9 m off,
because in SITL the height estimate is wrong while PX4 arms and sets home. Switching while still
climbing past takeoff-alt-m - 0.5 m therefore gives a better defined start than waiting for the hover.

Exit code 0: Offboard is active, or the approach has started. 1: it gave up, and says at which step.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
sys.dont_write_bytecode = True  # with --symlink-install, this is the source tree
from landing_monitor import BASE_AT_REST_M, BASE_IN_MODEL_M  # noqa: E402

NAV_HOLD, NAV_TAKEOFF, NAV_OFFBOARD = 4, 17, 14
NAN = math.nan
HEIGHT_OK_M, HEIGHT_OK_S = 0.3, 1.0  # PX4's height has settled: this close to the truth, for this long


class PilotSequence:
    """ROS-free. Call step() often; it returns the command to send now, or None."""

    def __init__(self, takeoff_alt_m, timeout_s=90.0, repeat_s=1.0, approach=False):
        self.alt, self.timeout_s, self.repeat_s = takeoff_alt_m, timeout_s, repeat_s
        self.approach = approach
        self.stage = 'wait for PX4'
        self.done, self.failed = False, None
        self.t0 = self.t_sent = self.t_height_ok = None

    def _send(self, t, command):
        """The command, at most once per repeat_s: PX4 may refuse it, and /fmu/in can lose it."""
        if self.t_sent is not None and t - self.t_sent < self.repeat_s - 1e-6:
            return None
        self.t_sent = t
        return command

    def _next(self, stage):
        self.stage, self.t_sent = stage, None

    def step(self, t, ready, altitude_m, armed, nav_state, approach_started=False, height_error_m=NAN):
        """height_error_m: PX4's height minus the true one (NaN: unknown); used with approach only."""
        self.t0 = t if self.t0 is None else self.t0
        if self.done or self.failed:
            return None
        if self.stage in ('climb', 'settle', 'offboard', 'approach') and not armed:
            self.failed = self.stage
            return None
        if t - self.t0 >= self.timeout_s:
            self.failed = self.stage
            return None
        if self.stage == 'wait for PX4' and ready:
            self._next('arm')
        if self.stage == 'arm' and armed:
            self._next('takeoff')
        if self.stage == 'takeoff' and nav_state == NAV_TAKEOFF:
            self._next('climb')
        if self.stage == 'climb' and self.approach and nav_state == NAV_HOLD:
            self._next('settle')
        if self.stage == 'settle':
            if not abs(height_error_m) < HEIGHT_OK_M:  # also if it is NaN
                self.t_height_ok = None
            elif self.t_height_ok is None:
                self.t_height_ok = t
            elif t - self.t_height_ok >= HEIGHT_OK_S - 1e-6:
                self._next('approach')
        if self.stage == 'climb' and not self.approach and altitude_m >= self.alt - 0.5:
            self._next('offboard')
        if (self.stage == 'offboard' and nav_state == NAV_OFFBOARD) or (self.stage == 'approach' and approach_started):
            self.done = True
            return None
        return self._send(t, self.stage) if self.stage in ('arm', 'takeoff', 'offboard', 'approach') else None


def command_fields(command):
    """Fields of the px4_msgs/VehicleCommand for 'arm', 'takeoff' or 'offboard'."""
    fields = {
        'arm': {'command': 400, 'param1': 1.0},                              # COMPONENT_ARM_DISARM
        'takeoff': {'command': 22, 'param1': NAN, 'param2': NAN, 'param3': NAN, 'param4': NAN,
                    'param5': NAN, 'param6': NAN, 'param7': NAN},            # NAV_TAKEOFF: here, MIS_TAKEOFF_ALT
        'offboard': {'command': 176, 'param1': 1.0, 'param2': 6.0},          # DO_SET_MODE: custom mode, OFFBOARD
    }[command]
    # timestamp 0: PX4 stamps it on receipt (any other value would be on the wrong clock).
    return {'timestamp': 0, 'target_system': 1, 'target_component': 1, 'source_system': 1, 'source_component': 1,
            'from_external': True, **fields}


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from std_srvs.srv import Trigger

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--takeoff-alt-m', type=float, required=True)
    ap.add_argument('--timeout-s', type=float, default=90.0)
    ap.add_argument('--approach', action='store_true', help='start the GPS approach instead of Offboard')
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('test_pilot', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pilot = PilotSequence(a.takeoff_alt_m, a.timeout_s, approach=a.approach)
    last = {}
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', lambda m: last.update(status=m),
                             qos_profile_sensor_data)
    node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                             lambda m: last.update(lpos=m), qos_profile_sensor_data)
    # PX4's height is 0 where the drone stood at rest on the ground (z = 0 in our worlds).
    node.create_subscription(Odometry, '/sim/truth/drone_odom', lambda m: last.update(
        true_height_m=m.pose.pose.position.z + BASE_IN_MODEL_M - BASE_AT_REST_M), qos_profile_sensor_data)
    pub = node.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
    start = node.create_client(Trigger, '/landing/start_approach')

    def on_answer(future):
        answer = future.result()
        last['approach_started'] = last.get('approach_started', False) or answer.success
        if not answer.success:
            print(f'test_pilot: the approach was refused: {answer.message}', flush=True)

    def tick():
        t = node.get_clock().now().nanoseconds * 1e-9
        status, lpos = last.get('status'), last.get('lpos')
        if not t:
            return
        stage = pilot.stage
        command = pilot.step(
            t,
            ready=bool(status and lpos and status.pre_flight_checks_pass and lpos.xy_valid and lpos.z_valid),
            altitude_m=-lpos.z if lpos else 0.0,
            armed=bool(status and status.arming_state == VehicleStatus.ARMING_STATE_ARMED),
            nav_state=status.nav_state if status else 0,
            approach_started=last.get('approach_started', False),
            height_error_m=-lpos.z - last['true_height_m'] if lpos and 'true_height_m' in last else NAN)
        if pilot.stage != stage:
            print(f'test_pilot: {t:.2f} s: {pilot.stage} (altitude {-lpos.z:.2f} m)', flush=True)
        if command == 'approach':
            if start.service_is_ready():
                start.call_async(Trigger.Request()).add_done_callback(on_answer)
            else:
                print('test_pilot: /landing/start_approach is not there (yet)', flush=True)
        elif command:
            pub.publish(VehicleCommand(**command_fields(command)))

    node.create_timer(0.02, tick)
    try:
        while rclpy.ok() and not (pilot.done or pilot.failed):
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    if pilot.done:
        print('test_pilot: ' + ('the approach has started' if a.approach else 'Offboard is active'), flush=True)
        return 0
    print(f'test_pilot: GAVE UP at "{pilot.failed or pilot.stage}"', flush=True)
    return 1


if __name__ == '__main__':
    sys.exit(main())
