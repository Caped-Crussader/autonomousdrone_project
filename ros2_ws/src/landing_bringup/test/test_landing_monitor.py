"""LandingRecorder, the ROS-free core of landing_monitor.py, on synthetic flights (plan Task 12).

Heights: the x500's odometry is its model frame; base_link is 0.24 m above it and the sensor
0.127 m below base_link, so sensor = model + 0.113 m. The pad top is at z = 0.15 m.
"""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from landing_monitor import LandingRecorder  # noqa: E402

NAN = math.nan
OFFBOARD, HOLD = 14, 4
PAD = (0.0, 0.0, 0.15)
UPRIGHT = (1.0, 0.0, 0.0, 0.0)


def model_z(h_sensor):
    return h_sensor + PAD[2] - 0.113


class Flight:
    """Feeds a recorder at 250 Hz (truth) and 50 Hz (setpoints) while the time runs."""

    def __init__(self, **kw):
        kw.setdefault('pad_xyz', PAD)
        kw.setdefault('timeout_s', 200.0)
        self.r = LandingRecorder(**kw)
        self.t, self.h, self.xy, self.vz_cmd, self.quat = 0.0, model_z_to_h(0.0), (6.0, 4.0), NAN, UPRIGHT
        self.n = 0
        self.streaming = True

    def run(self, seconds, climb=0.0):
        """Fly `seconds`, climbing at `climb` m/s (negative: sinking)."""
        for _ in range(round(seconds * 250)):
            self.t += 0.004
            self.n += 1
            self.h += climb * 0.004
            self.r.on_odom(self.t, (*self.xy, model_z(self.h)), self.quat)
            if self.streaming and self.n % 5 == 0:
                self.r.on_setpoint(self.t, self.vz_cmd)
        return self

    def takeoff(self, h=10.0):
        self.r.on_state(self.t, 'IDLE')
        self.r.on_landed(self.t, True)
        self.r.on_status(self.t, HOLD, True)
        self.run(0.2)
        self.r.on_landed(self.t, False)
        self.h = h
        self.run(0.2)
        self.r.on_status(self.t, OFFBOARD, True)
        self.r.on_state(self.t, 'SEARCH')
        return self.run(0.1)

    def state(self, name):
        self.r.on_state(self.t, name)
        return self

    def land_at(self, x, y):
        """1 s of COMMIT from 0.2 m above the pad, touching down at 0.35 m/s, then `landed`."""
        self.xy, self.h, self.vz_cmd = (x, y), 0.30, 0.35
        self.state('COMMIT').run(0.2).run(0.572, climb=-0.35).run(0.228)
        self.r.on_landed(self.t, True)
        self.state('TOUCHDOWN').run(0.1)
        self.r.on_status(self.t, OFFBOARD, False)
        self.state('IDLE')
        return self


def model_z_to_h(z):
    return z + 0.113 - PAD[2]


# ---------------------------------------------------------------- outcome

def test_landing_near_the_centre_is_on_the_pad():
    f = Flight().takeoff().state('HOMING').run(1.0).state('TRACK').run(1.0).land_at(0.03, -0.04)
    f.run(2.0)
    r = f.r.result()
    assert f.r.finished
    assert r['outcome'] == 'landed_on_pad'
    assert r['touchdown_error_m'] == pytest.approx(0.05, abs=1e-6)
    assert r['states_visited'] == ['IDLE', 'SEARCH', 'HOMING', 'TRACK', 'COMMIT', 'TOUCHDOWN', 'IDLE']
    assert r['duration_s'] == pytest.approx(3.1, abs=0.05)  # Offboard engaged -> first landed
    assert not r['crashed']


@pytest.mark.parametrize('error, outcome', [(0.179, 'landed_on_pad'), (0.181, 'landed_off_pad')])
def test_on_pad_limit_is_18_cm(error, outcome):
    assert Flight().takeoff().land_at(error, 0.0).run(2.0).r.result()['outcome'] == outcome


def test_error_is_measured_from_the_pad_not_the_origin():
    f = Flight(pad_xyz=(2.0, 1.0, 0.15)).takeoff().land_at(2.0, 1.06).run(2.0)
    assert f.r.result()['touchdown_error_m'] == pytest.approx(0.06, abs=1e-6)


def test_moving_pad_uses_the_pad_odometry():
    f = Flight().takeoff()
    f.r.on_pad(f.t, (5.0, 5.0, 0.15))
    assert f.land_at(5.0, 5.02).run(2.0).r.result()['touchdown_error_m'] == pytest.approx(0.02, abs=1e-6)


def test_touchdown_is_the_first_landed_after_the_flight():
    # `landed` is also true before take-off (at the spawn point) and may flicker afterwards.
    f = Flight().takeoff().land_at(0.05, 0.0)
    f.r.on_landed(f.t, False)
    f.xy = (0.5, 0.0)
    f.run(0.1)
    f.r.on_landed(f.t, True)
    assert f.r.result()['touchdown_error_m'] == pytest.approx(0.05, abs=1e-6)


def test_exit_without_landing_is_exited_and_watched_for_a_while():
    f = Flight().takeoff().state('HOMING').run(1.0)
    f.state('EXIT').state('IDLE').run(1.0)
    assert not f.r.finished  # keep watching: it must also hold its height afterwards
    f.r.on_status(f.t, HOLD, True)
    f.run(6.0)
    r = f.r.result()
    assert f.r.finished
    assert r['outcome'] == 'exited'
    assert r['touchdown_error_m'] is None
    assert r['nav_state_end'] == HOLD


def test_nothing_happening_is_a_timeout():
    f = Flight(timeout_s=5.0).takeoff().run(3.0)
    assert not f.r.finished
    f.run(3.0)
    assert f.r.finished
    assert f.r.result()['outcome'] == 'timeout'


def test_result_is_plain_json():
    r = Flight(timeout_s=1.0).run(2.0).r.result()  # never even took off
    assert json.loads(json.dumps(r, allow_nan=False)) == r
    assert r['outcome'] == 'timeout' and r['engaged'] is None


# ---------------------------------------------------------------- heights

def test_minimum_sensor_height_counts_only_while_engaged():
    f = Flight().takeoff().state('HOMING').run(5.0, climb=-1.0)  # 10 m -> 5 m
    f.state('EXIT').state('IDLE').run(6.0)
    r = f.r.result()
    assert r['min_sensor_height_m'] == pytest.approx(5.0, abs=0.01)  # not the take-off from the ground
    assert r['engaged']['h_sensor_m'] == pytest.approx(10.0, abs=0.01)
    assert r['engaged']['xy_m'] == pytest.approx(math.hypot(6, 4), abs=0.01)


def test_minimum_sensor_height_includes_the_time_after_exit():
    f = Flight().takeoff().state('EXIT').state('IDLE').run(2.0, climb=-1.0)
    assert f.r.result()['min_sensor_height_m'] == pytest.approx(8.0, abs=0.01)


def test_heights_follow_the_tilt():
    # Rolled by 60 deg, the sensor is only 0.113 * cos(60) above the model frame.
    f = Flight().takeoff(10.0)
    f.quat = (math.cos(math.radians(30)), math.sin(math.radians(30)), 0.0, 0.0)
    f.run(0.02)
    assert f.r.result()['min_sensor_height_m'] == pytest.approx(10.0 - 0.113 / 2, abs=1e-3)


# ---------------------------------------------------------------- crash

def test_a_flip_is_a_crash():
    f = Flight().takeoff()
    f.quat = (math.cos(math.radians(40)), math.sin(math.radians(40)), 0.0, 0.0)  # 80 deg
    f.run(0.1)
    r = f.r.result()
    assert r['crashed'] and r['max_tilt_deg'] == pytest.approx(80, abs=0.1)


def test_a_hard_impact_is_a_crash_and_a_normal_touchdown_is_not():
    soft = Flight().takeoff(1.0)
    soft.xy = (0.0, 0.0)
    soft.run(0.9 / 0.35, climb=-0.35).run(1.0)
    assert not soft.r.result()['crashed']
    assert soft.r.result()['touch_speed_m_s'] == pytest.approx(0.35, abs=0.02)
    hard = Flight().takeoff(1.0)
    hard.xy = (0.0, 0.0)
    hard.run(0.9 / 2.0, climb=-2.0).run(1.0)
    assert hard.r.result()['crashed']


def test_impact_beside_the_pad_is_seen_too():
    f = Flight().takeoff(1.0)  # 7 m away from the pad: the ground is 0.15 m lower
    f.run((1.0 - 0.10 + 0.15) / 2.0, climb=-2.0).run(1.0)
    assert f.r.result()['crashed']


def test_beside_the_pad_the_ground_is_lower_than_the_pad():
    f = Flight().takeoff(1.0)
    f.run((1.0 - 0.10) / 2.0, climb=-2.0).run(1.0)  # stops level with the pad, 0.15 m above the ground
    assert not f.r.result()['crashed'] and f.r.result()['touch_speed_m_s'] is None


# ---------------------------------------------------------------- faults (S3)

SCHEDULE = [(3.0, 1), (1.0, 2), (0.4, 1)]


def tracking(h=3.0, vz=0.8, **kw):
    kw.setdefault('schedule', SCHEDULE)
    f = Flight(**kw).takeoff(h).state('TRACK')
    f.xy, f.vz_cmd = (0.0, 0.0), vz
    return f.run(0.02)  # the last setpoint is a descent


def test_fault_reaction_and_altitude_loss():
    f = tracking(3.0)
    f.r.on_fault(f.t, True)
    f.run(0.10, climb=-0.8)  # still sinking, command unchanged
    f.vz_cmd = 0.0
    f.run(0.10, climb=-0.5)  # command stopped, braking
    f.vz_cmd = -0.5
    f.run(1.0, climb=0.5)    # RECOVER climbs
    f.r.on_fault(f.t, False)
    f.vz_cmd = 0.8
    f.run(1.0, climb=-0.8)   # after the fault: not counted
    (e,) = f.r.result()['faults']
    assert (e['trigger_h_m'], e['kind']) == (3.0, 1)
    assert e['descent_stop_s'] == pytest.approx(0.12, abs=0.021)
    assert e['descent_resumed'] is False
    assert e['descent_m'] == pytest.approx(0.13, abs=0.005)
    assert e['duration_s'] == pytest.approx(1.2, abs=0.01)
    assert e['ended_by'] == 'cleared'


def test_a_position_hold_stops_the_descent_too():
    f = tracking(1.0)
    f.r.on_fault(f.t, True)
    f.vz_cmd = NAN
    f.run(0.5)
    f.r.on_fault(f.t, False)
    (e,) = f.r.result()['faults']
    assert e['kind'] == 2 and e['descent_stop_s'] <= 0.021 and e['descent_resumed'] is False


def test_descending_again_during_the_fault_is_reported():
    f = tracking(3.0)
    f.r.on_fault(f.t, True)
    f.vz_cmd = 0.0
    f.run(0.2)
    f.vz_cmd = 0.1
    f.run(0.1)
    f.r.on_fault(f.t, False)
    assert f.r.result()['faults'][0]['descent_resumed'] is True


def test_never_stopping_the_descent_is_reported_as_null():
    f = tracking(3.0)
    f.r.on_fault(f.t, True)
    f.run(0.6, climb=-0.8)
    f.r.on_fault(f.t, False)
    (e,) = f.r.result()['faults']
    assert e['descent_stop_s'] is None and e['descent_m'] == pytest.approx(0.48, abs=0.01)


def test_fault_active_outside_track_is_not_an_injected_fault():
    # fault_active is also true whenever the pad is simply out of view.
    f = Flight(schedule=SCHEDULE).takeoff()
    f.r.on_fault(f.t, True)
    f.state('HOMING').run(1.0, climb=-1.0)
    f.state('TRACK').run(0.1)
    f.r.on_fault(f.t, False)
    assert f.r.result()['faults'] == []


@pytest.mark.parametrize('state', ['COMMIT', 'IDLE'])
def test_commit_or_idle_ends_the_fault_interval(state):
    f = tracking(0.4, vz=0.1)
    f.r.on_fault(f.t, True)
    f.run(0.1, climb=-0.1)
    f.state(state)
    f.vz_cmd = 0.35
    f.run(0.5, climb=-0.35)
    (e,) = f.r.result()['faults']
    assert e['ended_by'] == state and e['duration_s'] == pytest.approx(0.1, abs=0.01)
    assert e['descent_m'] == pytest.approx(0.01, abs=0.002)


def test_recover_does_not_end_the_fault_interval():
    f = tracking(3.0)
    f.r.on_fault(f.t, True)
    f.state('RECOVER')
    f.vz_cmd = -0.5
    f.run(0.5)
    f.r.on_fault(f.t, False)
    assert f.r.result()['faults'][0]['duration_s'] == pytest.approx(0.5, abs=0.01)


def test_a_fault_still_open_at_the_end_is_in_the_result():
    f = tracking(3.0)
    f.r.on_fault(f.t, True)
    f.run(0.5)
    (e,) = f.r.result()['faults']
    assert e['ended_by'] == 'end' and e['duration_s'] == pytest.approx(0.5, abs=0.01)


# ---------------------------------------------------------------- the landing node dies (S5)

def test_killed_node_and_hold():
    f = Flight().takeoff().state('HOMING').run(1.0, climb=-1.0)
    f.streaming = False
    f.run(0.55, climb=-1.0)
    f.r.on_status(f.t, HOLD, True)
    f.run(1.0, climb=-0.2)
    assert not f.r.finished
    f.run(8.0)
    r = f.r.result()
    assert f.r.finished
    assert r['outcome'] == 'offboard_lost'
    loss = r['offboard_loss']
    assert loss['state'] == 'HOMING'
    assert loss['hold_after_s'] == pytest.approx(0.55, abs=0.03)
    assert loss['height_lost_m'] == pytest.approx(0.75, abs=0.03)
    assert loss['h_sensor_m'] == pytest.approx(9.0, abs=0.03)
    assert r['nav_state_end'] == HOLD


def test_killed_node_and_px4_never_holds():
    f = Flight().takeoff().run(1.0)
    f.streaming = False
    f.run(12.0)
    assert f.r.finished
    assert f.r.result()['offboard_loss']['hold_after_s'] is None


def test_a_short_gap_in_the_setpoints_is_not_a_dead_node():
    f = Flight().takeoff().run(1.0)
    f.streaming = False
    f.run(0.4)
    f.streaming = True
    f.run(10.0)
    r = f.r.result()
    assert not f.r.finished and r['offboard_loss'] is None and r['outcome'] == 'timeout'


def test_no_setpoints_before_offboard_is_normal():
    f = Flight()
    f.streaming = False
    f.r.on_state(0.0, 'IDLE')
    f.r.on_status(0.0, HOLD, True)
    f.run(20.0)
    assert not f.r.finished and f.r.result()['offboard_loss'] is None


# ---------------------------------------------------------------- GPS approach (S7)

def climb_and_approach(**kw):
    f = Flight(**kw)
    f.r.on_status(f.t, HOLD, True)
    f.h, f.xy = 10.0, (60.0, 0.0)
    f.run(0.2)
    f.r.on_approach(f.t, 'FLY_TO_PAD')
    return f.run(1.0)


def test_a_landing_after_an_approach_is_a_landing():
    f = climb_and_approach()
    f.r.on_approach(f.t, 'HANDOVER')
    f.r.on_status(f.t, OFFBOARD, True)
    f.r.on_approach(f.t, 'OFF: handed over to Offboard')
    f.state('SEARCH').land_at(0.02, 0.0).run(2.0)
    r = f.r.result()
    assert r['outcome'] == 'landed_on_pad' and r['takeover'] is None
    assert r['approach']['states'] == ['FLY_TO_PAD', 'HANDOVER', 'OFF']


def test_commands_after_a_take_over_are_counted():
    f = climb_and_approach(watch_s=5.0)
    f.r.on_command(f.t)            # before the take-over: fine
    f.r.on_status(f.t, 5, True)
    f.run(0.5)
    f.r.on_command(f.t)
    f.run(10.0)
    r = f.r.result()
    assert f.r.finished and r['outcome'] == 'no_offboard'
    assert r['takeover']['nav_state'] == 5 and r['takeover']['commands_after'] == 1


def test_an_approach_that_ends_without_offboard_ends_the_watch():
    f = climb_and_approach()
    f.r.on_approach(f.t, 'OFF: timeout')
    f.run(6.0)
    r = f.r.result()
    assert f.r.finished and r['outcome'] == 'no_offboard' and r['approach']['end_reason'] == 'timeout'
    assert r['final_distance_m'] == pytest.approx(60.0) and r['min_sensor_height_m'] == pytest.approx(10.0)


def test_the_end_of_the_approach_has_a_time():
    f = climb_and_approach(watch_s=5.0)
    t = f.t
    f.r.on_approach(f.t, 'OFF: timeout')
    f.run(1.0)
    assert f.r.result()['approach']['t_end'] == t


def test_only_refused_starts_are_reported_but_are_no_approach():
    f = Flight()
    f.r.on_approach(f.t, 'OFF: refused: PX4 is not in Hold')
    f.run(1.0)
    a = f.r.result()['approach']
    assert a['refused'] == ['PX4 is not in Hold'] and a['states'] == [] and f.r.result()['outcome'] == 'timeout'


def test_a_return_that_lands_is_still_no_offboard():
    # S7d: PX4 may already be back home and on the ground. That is no landing of ours.
    f = climb_and_approach(watch_s=40.0)
    f.r.on_status(f.t, 5, True)
    f.run(9.9, climb=-1.0)
    f.r.on_landed(f.t, True)
    f.run(0.1)
    f.r.on_status(f.t, HOLD, False)  # what PX4 says after the landing does not count any more
    r = f.r.result()
    assert f.r.finished and r['outcome'] == 'no_offboard' and r['nav_state_end'] == 5
    assert r['touchdown_error_m'] is None


def test_an_approach_that_is_expected_to_fail_but_engages_is_judged_as_a_landing():
    f = climb_and_approach(watch_s=5.0)
    f.r.on_status(f.t, OFFBOARD, True)
    f.state('SEARCH').run(10.0)
    assert not f.r.finished and f.r.result()['outcome'] == 'timeout'
