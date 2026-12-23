"""PilotSequence, the ROS-free core of test_pilot.py: arm, take off, switch to Offboard."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from test_pilot import PilotSequence, command_fields  # noqa: E402

HOLD, TAKEOFF, OFFBOARD = 4, 17, 14


class Px4:
    """Just enough PX4 (and landing node): it obeys each command after having refused it `refuse` times."""

    def __init__(self, refuse=None):
        self.ready, self.armed, self.nav, self.z = True, False, HOLD, -0.4  # the EKF height starts off wrong
        self.refuse = dict(refuse or {})
        self.sent = []
        self.approach_started = False
        self.t_hold, self.settle_s = None, 0.0  # its height stays wrong this long after the take-off
        self.height_error_m = 1.8

    def command(self, t, c):
        self.sent.append((round(t, 2), c))
        if self.refuse.get(c, 0) > 0:
            self.refuse[c] -= 1
        elif c == 'arm':
            self.armed = True
        elif c == 'takeoff':
            self.nav = TAKEOFF
        elif c == 'offboard':
            self.nav = OFFBOARD
        elif c == 'approach':
            self.approach_started = True


def fly(pilot, px4, seconds):
    t = 0.0
    while t < seconds and not (pilot.done or pilot.failed):
        t += 0.02
        if px4.nav == TAKEOFF:
            px4.z -= 1.5 * 0.02
            if -px4.z >= 10.0:  # the take-off ends in Hold
                px4.nav, px4.t_hold = HOLD, t
        c = pilot.step(t, ready=px4.ready, altitude_m=-px4.z, armed=px4.armed, nav_state=px4.nav,
                       approach_started=px4.approach_started,
                       height_error_m=0.1 if px4.t_hold and t >= px4.t_hold + px4.settle_s else px4.height_error_m)
        if c:
            px4.command(t, c)
    return t


def test_order_and_altitude():
    px4, pilot = Px4(), PilotSequence(10.0)
    fly(pilot, px4, 60)
    assert pilot.done and not pilot.failed
    assert [c for _, c in px4.sent] == ['arm', 'takeoff', 'offboard']
    assert 9.5 <= -px4.z < 9.6  # engaged at takeoff_alt_m - 0.5, not earlier and not much later


def test_nothing_is_sent_before_px4_is_ready():
    px4, pilot = Px4(), PilotSequence(10.0)
    px4.ready = False
    fly(pilot, px4, 20)
    assert px4.sent == [] and not pilot.done


def test_refused_commands_are_repeated_once_a_second():
    px4, pilot = Px4({'arm': 3, 'offboard': 2}), PilotSequence(10.0)
    fly(pilot, px4, 60)
    assert pilot.done
    arms = [t for t, c in px4.sent if c == 'arm']
    assert len(arms) == 4 and all(b - a == pytest.approx(1.0, abs=0.03) for a, b in zip(arms, arms[1:]))
    assert [c for _, c in px4.sent].count('offboard') == 3


def test_it_gives_up_and_says_where():
    px4, pilot = Px4({'arm': 10**6}), PilotSequence(10.0, timeout_s=15.0)
    t = fly(pilot, px4, 60)
    assert pilot.failed == 'arm' and t == pytest.approx(15.0, abs=0.1)


def test_a_disarm_during_the_climb_is_a_failure_not_a_long_wait():
    px4, pilot = Px4(), PilotSequence(10.0)
    fly(pilot, px4, 4)
    px4.armed, px4.nav = False, HOLD
    fly(pilot, px4, 1)
    assert pilot.failed == 'climb'


def test_command_numbers():
    arm, takeoff, offboard = map(command_fields, ('arm', 'takeoff', 'offboard'))
    assert arm['command'] == 400 and arm['param1'] == 1.0
    assert offboard['command'] == 176 and (offboard['param1'], offboard['param2']) == (1.0, 6.0)
    # Take-off here, to MIS_TAKEOFF_ALT: a 0 in latitude / longitude would mean the Gulf of Guinea.
    assert takeoff['command'] == 22 and all(math.isnan(takeoff[p]) for p in ('param5', 'param6', 'param7'))
    for c in (arm, takeoff, offboard):
        assert c['timestamp'] == 0 and c['from_external'] is True
        assert c['target_system'] == c['target_component'] == c['source_system'] == c['source_component'] == 1


def test_approach_is_started_from_hold_instead_of_offboard():
    px4, pilot = Px4({'approach': 2}), PilotSequence(10.0, approach=True)
    fly(pilot, px4, 60)
    assert pilot.done and px4.nav == HOLD
    assert [c for _, c in px4.sent] == ['arm', 'takeoff', 'approach', 'approach', 'approach']


@pytest.mark.parametrize('wrong_by', [1.8, -1.8, math.nan])  # nan: no true height yet
def test_the_approach_starts_only_once_px4s_height_is_right(wrong_by):
    # In SITL, PX4's height can be 2 m wrong when the take-off ends, and the hover can look steady for
    # seconds before that settles. Started then, the approach begins 2 m too low (S7e: 8.0 m, not 10 m).
    px4, pilot = Px4(), PilotSequence(10.0, approach=True)
    px4.settle_s, px4.height_error_m = 5.0, wrong_by
    fly(pilot, px4, 60)
    assert pilot.done
    (started,) = [t for t, c in px4.sent if c == 'approach']
    assert started == pytest.approx(px4.t_hold + 5.0 + 1.0, abs=0.05)  # right for 1 s without a break


def test_it_says_so_if_the_height_never_gets_right():
    px4, pilot = Px4(), PilotSequence(10.0, approach=True, timeout_s=40.0)
    px4.settle_s = 100.0
    fly(pilot, px4, 60)
    assert pilot.failed == 'settle' and 'approach' not in [c for _, c in px4.sent]
