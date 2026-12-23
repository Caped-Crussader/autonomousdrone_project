#!/usr/bin/env python3
"""landing_monitor.py — watches one landing and writes what happened to result.json (plan Task 12).

    ros2 run landing_bringup landing_monitor.py --out result.json [--pad-pose "x y z r p y"]
        [--fault-schedule "3.0 1 0  1.0 2 0.5"] [--timeout-s 200] [--on-pad-limit-m 0.18] [--watch-s 40]

Start it before take-off, next to the running sim. It ends by itself after the landing, after an
EXIT, after the landing node has died, or at the timeout. It judges nothing: summarize.py
compares result.json with the scenario's pass rule. All times are sim time.

After a GPS approach that did not lead to Offboard, it ends 5 s after the approach ended, or, with
--watch-s, that long after the approach started. It also ends when the drone lands without Offboard.

result.json:
  outcome            landed_on_pad | landed_off_pad | exited | offboard_lost | timeout | no_offboard
                     (no_offboard: an approach was started, but PX4 never went to Offboard)
  touchdown_error_m  base_link to pad centre, horizontal, at the first `landed` after the flight
  states_visited     every /landing/state in order; `timeline` adds time, height and distance
  duration_s         from Offboard engaged to `landed` (or to the end of the watch)
  faults             one entry per injected fault: fault_active turned true while in TRACK.
                     (It is also true whenever the pad is just out of view; that is no fault.)
      trigger_h_m, kind   the fault_schedule entry nearest to the true sensor height
      descent_stop_s      time to the first setpoint without a descent; null: there was none
      descent_resumed     a later setpoint during the fault commanded a descent again
      descent_m           largest true loss of altitude during the fault
      duration_s, ended_by   until the fault cleared, or until COMMIT / IDLE, or the end
  min_sensor_height_m  true sensor height above the pad top, from Offboard engaged (or from the start
                     of the approach) to the end
  engaged            time, sensor height and distance to the pad when Offboard was engaged
  offboard_loss      the setpoints stopped for good while PX4 was in Offboard: the FSM state and
                     height then, hold_after_s (to PX4's Hold; null: never), height_lost_m
  approach           null, or the GPS approach: time, sensor height and distance to the pad at its
                     start, states, end_reason and its time t_end, and refused: the reasons of all
                     refused starts
  takeover           null, or the first PX4 mode other than Hold during the approach: t, nav_state,
                     and commands_after: PX4 commands seen from 0.1 s later on (they are ours)
  final_distance_m   true horizontal distance to the pad centre at the end
  crashed            tilt above 60 deg, or a touch-down faster than 1 m/s
  nav_state_end, armed_end, max_tilt_deg, touch_speed_m_s, rtf (sim time / wall time)

While it runs it prints one line `EVENT {json}` per state change (landing and approach), for
run_scenario.py.
"""
import argparse
import collections
import json
import math
import os
import sys
import time

NAV_HOLD, NAV_OFFBOARD = 4, 14

# Geometry of the x500 and the pad model (kipa_sim): what "landed on the pad" means.
BASE_IN_MODEL_M = 0.24     # base_link above the model frame that the odometry reports
SENSOR_BELOW_BASE_M = 0.127
BASE_AT_REST_M = 0.227     # base_link above the surface the drone stands on
PAD_HALF_M = 0.375         # 0.75 m board
SKID_REACH_M = 0.187       # base_link to the skid corners
ON_PAD_LIMIT_M = 0.18      # < PAD_HALF_M - SKID_REACH_M: skids fully on the board at any yaw

EXIT_WATCH_S = 5.0         # after EXIT: does it keep its height?
NO_OFFBOARD_WATCH_S = 5.0  # after an approach that ended without Offboard
TAKEOVER_GRACE_S = 0.1     # our node needs PX4's next status message to notice a take-over
LOSS_WATCH_S = 8.0         # after the last setpoint: does PX4 hold?
LANDED_WATCH_S = 10.0      # after `landed`: at most this long until PX4 has disarmed
STREAM_GAP_S = 0.2         # setpoints come every 0.02 s
CRASH_TILT_DEG = 60.0      # PX4 itself never tilts beyond 45 deg
CRASH_SPEED_M_S = 1.0


class LandingRecorder:
    """ROS-free. Feed it every message with its sim time; `finished` says when to stop."""

    def __init__(self, pad_xyz, timeout_s, schedule=(), on_pad_limit_m=ON_PAD_LIMIT_M, watch_s=None):
        self.pad = tuple(pad_xyz)
        self.timeout_s = timeout_s
        self.schedule = [(float(h), int(k)) for h, k in schedule]
        self.on_pad_limit_m = on_pad_limit_m
        self.watch_s = watch_s
        self.finished = False
        self.t0 = self.t = None
        self.base = self.h = None        # true base_link position; sensor height above the pad top
        self.state = None
        self.timeline = []
        self.engaged = self.min_h = self.t_exit = None
        self.nav, self.armed, self.nav_log = None, False, []
        self.airborne = False
        self.landed = self.t_touch = self.error = None
        self.max_tilt = 0.0
        self.recent = collections.deque(maxlen=11)  # (t, base z) of the last 40 ms
        self.clear_of_ground = False
        self.touch_speed = None
        self.faults, self.fault, self.fault_active = [], None, False
        self.t_setpoint = self.at_setpoint = None  # the last setpoint; (sensor height, base z) at that time
        self.loss = None
        self.approach = None             # as in result.json; t is None until one has started
        self.t_approach_end = self.takeover = None
        self.offboard_seen = False

    # ---- inputs
    def on_pad(self, t, xyz):
        self.pad = tuple(xyz)

    def on_odom(self, t, xyz, q_wxyz):
        w, x, y, z = q_wxyz
        up = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))  # body z axis in the world
        self.t = t
        if self.t0 is None:
            self.t0 = t
        self.base = tuple(p + BASE_IN_MODEL_M * u for p, u in zip(xyz, up))
        self.h = xyz[2] + (BASE_IN_MODEL_M - SENSOR_BELOW_BASE_M) * up[2] - self.pad[2]
        self.max_tilt = max(self.max_tilt, math.degrees(math.acos(max(-1.0, min(1.0, up[2])))))
        self._contact()
        if (self.engaged or self._approached()) and self.t_touch is None:
            self.min_h = self.h if self.min_h is None else min(self.min_h, self.h)
        if self.fault:
            self.fault['top'] = max(self.fault['top'], self.base[2])
            self.fault['descent_m'] = max(self.fault['descent_m'], self.fault['top'] - self.base[2])
        self._watch_stream()
        self._check_finished()

    def on_state(self, t, state):
        self.state = state
        self.timeline.append({'t': t, 'state': state, 'h_sensor_m': self.h, 'xy_m': self._xy()})
        if state == 'SEARCH' and not self.engaged:
            self.engaged = {'t': t, 'h_sensor_m': self.h, 'xy_m': self._xy()}
        if state == 'EXIT' and self.t_exit is None:
            self.t_exit = t
        if state in ('COMMIT', 'IDLE'):
            self._end_fault(t, state)

    def on_approach(self, t, text):
        """A message of /landing/approach_state. Returns the event to print, or None."""
        state, _, reason = text.partition(': ')
        if state == 'OFF' and not reason and not self._approached():
            return None  # start-up
        if self.approach is None:
            self.approach = {'t': None, 'h_sensor_m': None, 'xy_m': None, 'states': [], 'end_reason': None,
                             't_end': None, 'refused': []}
        a = self.approach
        if reason.startswith('refused: '):
            a['refused'].append(reason[len('refused: '):])
            return None
        if a['t'] is None:
            a.update(t=t, h_sensor_m=self.h, xy_m=self._xy())
        a['states'].append(state)
        if state == 'OFF':
            a['end_reason'], a['t_end'], self.t_approach_end = reason, t, t
        return {'t': t, 'state': state, 'h_sensor_m': self.h, 'xy_m': self._xy()}

    def on_command(self, t):
        if self.takeover and t > self.takeover['t'] + TAKEOVER_GRACE_S:
            self.takeover['commands_after'] += 1

    def on_fault(self, t, active):
        started = active and not self.fault_active
        self.fault_active = active
        if not active:
            self._end_fault(t, 'cleared')
        elif started and self.state == 'TRACK' and self.base:
            h, kind = min(self.schedule, key=lambda e: abs(e[0] - self.h), default=(None, None))
            self.fault = {'trigger_h_m': h, 'kind': kind, 't': t, 'h_sensor_m': self.h, 'descent_stop_s': None,
                          'descent_resumed': False, 'descent_m': 0.0, 'top': self.base[2]}

    def on_setpoint(self, t, vz):
        self.t_setpoint, self.at_setpoint = t, (self.h, self.base[2]) if self.base else None
        if self.loss and self.loss['hold_after_s'] is None:
            self.loss = None  # only a gap: the node is alive
        if self.fault:
            if not vz > 0.0:  # climbing, level, or NaN = position hold
                if self.fault['descent_stop_s'] is None:
                    self.fault['descent_stop_s'] = t - self.fault['t']
            elif self.fault['descent_stop_s'] is not None:
                self.fault['descent_resumed'] = True

    def on_status(self, t, nav_state, armed):
        if self.finished:
            return  # e.g. the mode PX4 changes to after a landing
        if (nav_state, armed) != (self.nav, self.armed):
            self.nav_log.append([t, nav_state, armed])
        self.nav, self.armed = nav_state, armed
        self.offboard_seen = self.offboard_seen or nav_state == NAV_OFFBOARD
        if self._no_offboard() and not self.takeover and nav_state != NAV_HOLD:
            self.takeover = {'t': t, 'nav_state': nav_state, 'commands_after': 0}
        if self.loss and nav_state == NAV_HOLD and self.loss['hold_after_s'] is None:
            self.loss['hold_after_s'] = t - self.loss['t']

    def on_landed(self, t, landed):
        self.landed = landed
        if landed and self.airborne and self.t_touch is None and self.base:
            self.t_touch, self.error = t, self._xy()

    # ---- helpers
    def _approached(self):
        return self.approach is not None and self.approach['t'] is not None

    def _no_offboard(self):
        return self._approached() and not self.offboard_seen

    def _xy(self):
        return math.hypot(self.base[0] - self.pad[0], self.base[1] - self.pad[1]) if self.base else None

    def _contact(self):
        over_pad = max(abs(self.base[0] - self.pad[0]), abs(self.base[1] - self.pad[1])) < PAD_HALF_M + SKID_REACH_M
        clearance = self.base[2] - BASE_AT_REST_M - (self.pad[2] if over_pad else 0.0)
        self.recent.append((self.t, self.base[2]))
        if clearance > 0.10:
            self.clear_of_ground = True
            self.airborne = self.airborne or clearance > 0.5
        elif clearance < 0.02 and self.clear_of_ground:
            self.clear_of_ground = False
            (ta, za), (tb, zb) = self.recent[0], self.recent[-1]
            self.touch_speed = max(self.touch_speed or 0.0, (za - zb) / (tb - ta) if tb > ta else 0.0)

    def _end_fault(self, t, why):
        if self.fault:
            f, self.fault = self.fault, None
            del f['top']
            self.faults.append({**f, 'duration_s': t - f['t'], 'ended_by': why})

    def _watch_stream(self):
        if self.loss:
            if self.t <= self.loss['t'] + 2.0:
                self.loss['height_lost_m'] = max(self.loss['height_lost_m'], self.loss['z'] - self.base[2])
        elif (self.nav == NAV_OFFBOARD and self.armed and self.at_setpoint and self.t_touch is None
              and self.t - self.t_setpoint > STREAM_GAP_S):
            h, z = self.at_setpoint
            self.loss = {'t': self.t_setpoint, 'state': self.state, 'h_sensor_m': h, 'z': z,
                         'hold_after_s': None, 'height_lost_m': max(0.0, z - self.base[2])}

    def _check_finished(self):
        t = self.t
        if self._no_offboard():
            if self.watch_s is not None:
                done = t > self.approach['t'] + self.watch_s
            else:
                done = self.t_approach_end is not None and t > self.t_approach_end + NO_OFFBOARD_WATCH_S
            done = done or self.t_touch is not None
        elif self.t_touch is not None:
            done = t > self.t_touch + (1.0 if not self.armed else LANDED_WATCH_S)
        elif self.loss:
            done = t > self.loss['t'] + LOSS_WATCH_S
        else:
            done = self.t_exit is not None and t > self.t_exit + EXIT_WATCH_S
        self.finished = self.finished or done or t > self.t0 + self.timeout_s

    # ---- output
    def result(self):
        if self.loss and self.t > self.loss['t'] + 1.0:
            outcome = 'offboard_lost'
        elif self._no_offboard():
            outcome = 'no_offboard'  # also if PX4 has landed it somewhere
        elif self.t_touch is not None:
            outcome = 'landed_on_pad' if self.error < self.on_pad_limit_m else 'landed_off_pad'
        else:
            outcome = 'exited' if self.t_exit is not None else 'timeout'
        faults = list(self.faults)
        if self.fault:
            open_fault = {k: v for k, v in self.fault.items() if k != 'top'}
            faults.append({**open_fault, 'duration_s': self.t - self.fault['t'], 'ended_by': 'end'})
        t_end = self.t_touch if self.t_touch is not None else self.t
        return {
            'outcome': outcome,
            'touchdown_error_m': None if outcome == 'no_offboard' else self.error,
            'states_visited': [e['state'] for e in self.timeline],
            'duration_s': t_end - self.engaged['t'] if self.engaged else None,
            'faults': faults,
            'min_sensor_height_m': self.min_h,
            'engaged': self.engaged,
            'approach': self.approach,
            'takeover': self.takeover,
            'final_distance_m': self._xy(),
            'offboard_loss': {k: v for k, v in self.loss.items() if k != 'z'} if self.loss else None,
            'crashed': self.max_tilt > CRASH_TILT_DEG or (self.touch_speed or 0.0) > CRASH_SPEED_M_S,
            'max_tilt_deg': self.max_tilt,
            'touch_speed_m_s': self.touch_speed,
            'nav_state_end': self.nav,
            'armed_end': self.armed,
            'nav_states': self.nav_log,
            'timeline': self.timeline,
        }


def parse_schedule(text):
    """'3.0 1 0  1.0 2 0.5' -> [(3.0, 1), (1.0, 2)]"""
    v = [float(x) for x in text.split()]
    if len(v) % 3:
        raise ValueError(f'fault_schedule: expected triples "trigger_h_m kind duration_s", got {text!r}')
    return [(v[i], int(v[i + 1])) for i in range(0, len(v), 3)]


def write_json(path, data):
    """Atomically, so that a reader never sees half a file."""
    with open(path + '.part', 'w') as f:
        json.dump(data, f, indent=1, allow_nan=False)
        f.write('\n')
    os.replace(path + '.part', path)


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleLandDetected, VehicleStatus
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Bool, String

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--pad-pose', default='0 0 0.15 0 0 0')
    ap.add_argument('--fault-schedule', default='')
    ap.add_argument('--timeout-s', type=float, default=200.0)
    ap.add_argument('--on-pad-limit-m', type=float, default=ON_PAD_LIMIT_M)
    ap.add_argument('--watch-s', type=float)
    a = ap.parse_args()
    rec = LandingRecorder([float(v) for v in a.pad_pose.split()][:3], a.timeout_s, parse_schedule(a.fault_schedule),
                          a.on_pad_limit_m, a.watch_s)

    # Ctrl-C and SIGTERM still write the result, as far as it got.
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = rclpy.create_node('landing_monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
    wall = {}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = stamp(m)
        wall.setdefault('start', (time.monotonic(), t))
        wall['end'] = (time.monotonic(), t)
        rec.on_odom(t, (p.x, p.y, p.z), (q.w, q.x, q.y, q.z))

    def on_pad(m):
        p = m.pose.pose.position
        rec.on_pad(stamp(m), (p.x, p.y, p.z))

    def on_state(m):
        rec.on_state(now(), m.data)
        print('EVENT ' + json.dumps(rec.timeline[-1]), flush=True)

    def on_approach(m):
        event = rec.on_approach(now(), m.data)
        if event:
            print('EVENT ' + json.dumps(event), flush=True)

    best_effort = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry, '/sim/truth/drone_odom', on_odom, best_effort)
    node.create_subscription(Odometry, '/sim/truth/pad_odom', on_pad, best_effort)
    node.create_subscription(String, '/landing/state', on_state, latched)
    node.create_subscription(String, '/landing/approach_state', on_approach, latched)
    node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', lambda m: rec.on_command(now()), 50)
    node.create_subscription(Bool, '/kipa_sim/fault_active', lambda m: rec.on_fault(now(), m.data), latched)
    node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                             lambda m: rec.on_setpoint(now(), float(m.velocity[2])), 50)
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                             lambda m: rec.on_status(now(), int(m.nav_state),
                                                     m.arming_state == VehicleStatus.ARMING_STATE_ARMED), best_effort)
    node.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                             lambda m: rec.on_landed(now(), bool(m.landed)), best_effort)

    print('landing_monitor: watching', flush=True)
    try:
        while rclpy.ok() and not rec.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    r = rec.result() if rec.t is not None else {'outcome': 'timeout'}
    r['complete'] = rec.finished
    if wall and wall['end'][0] > wall['start'][0]:
        r['rtf'] = (wall['end'][1] - wall['start'][1]) / (wall['end'][0] - wall['start'][0])
    write_json(a.out, r)
    error = r.get('touchdown_error_m')
    print(f"landing_monitor: {r['outcome']}" + (f', {error * 100:.1f} cm from the pad centre' if error is not None else '')
          + f' -> {a.out}', flush=True)
    return 0 if rec.finished else 1


if __name__ == '__main__':
    sys.exit(main())
