"""run_scenario.py: reading scenarios, planning the runs, and deciding which runs count.
Nothing is started here; the flights themselves are the test of the rest."""
import glob
import math
import os
import signal
import subprocess
import sys
import time

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import run_scenario as rs  # noqa: E402

LANDING_YAML = os.path.join(PKG, 'config', 'landing.yaml')
SCENARIOS = {os.path.basename(p)[:-5]: p for p in glob.glob(os.path.join(PKG, 'config', 'scenarios', '*.yaml'))}
MINIMAL = {'pad_pose': '0 0 0.15 0 0 0', 'drone_spawn_pose': '6 4 0 0 0 0', 'takeoff_alt_m': 10.0, 'runs': 4, 'seed': 100,
           'timeout_s': 150, 'pass': {'outcomes': ['landed_on_pad']}}


def scenario(tmp_path, **kw):
    p = tmp_path / 'sx.yaml'
    p.write_text(yaml.safe_dump({**MINIMAL, **kw}))
    return rs.load_scenario(str(p))


# ---------------------------------------------------------------- reading a scenario

@pytest.mark.parametrize('bad, word', [
    ({'takeof_alt_m': 10}, 'takeof_alt_m'),
    ({'pad_pose': '0 0 0.15'}, 'pad_pose'),
    ({'drone_spawn_pose': ['6 4 0 0 0 0', 'x 4 0 0 0 0']}, 'drone_spawn_pose'),
    ({'fault_schedule': '3.0 1'}, 'fault_schedule'),
    ({'gust': {'start_s': 1, 'duration_s': 2, 'force_n': [8, 0]}}, 'force_n'),
    ({'gust': {'start_s': 1, 'duration_s': 2, 'force_n': [8, 0, 0], 'state': 'TRAK'}}, 'TRAK'),
    ({'kill_node_at_s': [40, 10]}, 'kill_node_at_s'),
    ({'sensor_overrides': {'outdor_scale': 0.4}}, 'outdor_scale'),
    ({'pass': {'outcomes': ['landed_on_pad'], 'error_m': 0.1}}, 'error_m'),
    ({'pass': None}, 'pass'),
])
def test_a_mistake_in_a_scenario_is_refused(tmp_path, bad, word):
    with pytest.raises(ValueError, match=word):
        scenario(tmp_path, **bad)


def test_a_missing_key_is_refused(tmp_path):
    p = tmp_path / 'sx.yaml'
    p.write_text(yaml.safe_dump({k: v for k, v in MINIMAL.items() if k != 'timeout_s'}))
    with pytest.raises(ValueError, match='timeout_s'):
        rs.load_scenario(str(p))


# ---------------------------------------------------------------- planning the runs

def test_lists_are_taken_in_turn_and_every_attempt_has_its_own_seed(tmp_path):
    s = scenario(tmp_path, drone_spawn_pose=['6 4 0 0 0 0', '6 4 0 0 0 1.57'], fault_schedule=['3.0 1 0', '1.0 2 0.5'])
    runs = [rs.plan_run(s, slot=i, attempt=i) for i in range(4)]
    assert [r['drone_pose'] for r in runs] == ['6 4 0 0 0 0', '6 4 0 0 0 1.57'] * 2
    assert [r['fault_schedule'] for r in runs] == ['3.0 1 0', '1.0 2 0.5'] * 2
    assert [r['seed'] for r in runs] == [100, 101, 102, 103]
    # Replacing slot 1 as attempt 4: same variant, new noise.
    again = rs.plan_run(s, slot=1, attempt=4)
    assert again['drone_pose'] == '6 4 0 0 0 1.57' and again['seed'] == 104


def test_random_kill_time_is_in_range_and_repeatable(tmp_path):
    s = scenario(tmp_path, kill_node_at_s=[10, 40])
    times = [rs.plan_run(s, i, i)['kill_node_at_s'] for i in range(50)]
    assert all(10 <= t <= 40 for t in times) and max(times) - min(times) > 20
    assert times == [rs.plan_run(s, i, i)['kill_node_at_s'] for i in range(50)]
    assert rs.plan_run(scenario(tmp_path, kill_node_at_s=12), 0, 0)['kill_node_at_s'] == 12
    assert rs.plan_run(scenario(tmp_path), 0, 0)['kill_node_at_s'] is None


def test_px4_params_and_takeoff_altitude(tmp_path):
    env = rs.px4_env(scenario(tmp_path, px4_params={'COM_RCL_EXCEPT': 0}))
    assert env == {'PX4_PARAM_COM_RCL_EXCEPT': '0', 'PX4_PARAM_MIS_TAKEOFF_ALT': '10.0'}


def test_sensor_overrides_go_into_a_full_copy_of_landing_yaml(tmp_path):
    out = tmp_path / 'params.yaml'
    rs.write_params(LANDING_YAML, {'outdoor_scale': 0.4}, str(out))
    with open(LANDING_YAML) as f:
        want = yaml.safe_load(f)
    want['fake_kipa_node']['ros__parameters']['outdoor_scale'] = 0.4
    assert yaml.safe_load(out.read_text()) == want


# ---------------------------------------------------------------- which runs count

LANDED = {'outcome': 'landed_on_pad', 'touchdown_error_m': 0.02, 'faults': [], 'engaged': {'t': 50.0},
          'offboard_loss': None, 'complete': True, 'rtf': 1.0}


def why(s, attempt=0, result=LANDED, ekf_ok=True, gusts=0):
    return rs.why_invalid(rs.plan_run(s, attempt, attempt), result, ekf_ok, gusts)


def test_valid_run(tmp_path):
    assert why(scenario(tmp_path)) is None


def test_an_overloaded_computer_makes_a_run_invalid_whatever_its_outcome(tmp_path):
    assert 'overloaded' in why(scenario(tmp_path), ekf_ok=False)
    assert 'overloaded' in why(scenario(tmp_path), ekf_ok=False, result={**LANDED, 'outcome': 'timeout'})


def test_no_result_or_never_engaged_is_invalid(tmp_path):
    assert why(scenario(tmp_path), result=None)
    assert 'Offboard' in why(scenario(tmp_path), result={**LANDED, 'outcome': 'timeout', 'engaged': None})


def test_a_failed_landing_is_valid(tmp_path):
    for outcome in ('landed_off_pad', 'timeout', 'exited', 'offboard_lost'):
        assert why(scenario(tmp_path), result={**LANDED, 'outcome': outcome}) is None


def test_a_landing_without_all_its_faults_is_invalid(tmp_path):
    s = scenario(tmp_path, fault_schedule='3.0 1 0 1.0 2 0.5')
    one, two = {'trigger_h_m': 3.0, 'kind': 1}, {'trigger_h_m': 1.0, 'kind': 2}
    assert why(s, result={**LANDED, 'faults': [one, two]}) is None
    assert 'fault' in why(s, result={**LANDED, 'faults': [one]})
    assert 'fault' in why(s, result={**LANDED, 'faults': [one, one]})
    assert why(s, result={**LANDED, 'outcome': 'exited', 'faults': [one]}) is None  # it never got lower


def test_a_landing_without_all_its_gusts_is_invalid(tmp_path):
    g = {'start_s': 1, 'duration_s': 2, 'force_n': [8, 0, 0]}
    s = scenario(tmp_path, gust=[{**g, 'state': 'TRACK'}, {**g, 'state': 'COMMIT'}])
    assert 'gust' in why(s, gusts=1)
    assert why(s, gusts=2) is None


def test_a_node_that_was_not_killed_in_flight_is_invalid(tmp_path):
    s = scenario(tmp_path, kill_node_at_s=10)
    assert 'kill' in why(s)  # it had landed already
    assert why(s, result={**LANDED, 'outcome': 'offboard_lost', 'offboard_loss': {'state': 'TRACK'}}) is None


# ---------------------------------------------------------------- GPS approach

def test_pad_lat_lon_is_what_a_gps_receiver_on_the_pad_would_show():
    # Gazebo places GPS on the WGS84 ellipsoid: at this latitude 100 m is 0.00090373 deg north, 0.00093167 deg east.
    lat0, lon0 = rs.pad_lat_lon('0 0 0.15 0 0 0')
    world = open(os.path.join(PKG, '..', 'kipa_sim', 'worlds', 'kipa_landing.sdf.in')).read()
    assert (lat0, lon0) == tuple(float(world.split(f'<{k}>')[1].split('<')[0]) for k in ('latitude_deg', 'longitude_deg'))
    lat, lon = rs.pad_lat_lon('100 0 0.15 0 0 0', (100.0, 0.0))  # Gazebo x is east
    assert lat - lat0 == pytest.approx(0.00090373, abs=1e-8) and lon - lon0 == pytest.approx(0.00093167, abs=1e-8)


def test_approach_runs_get_coordinates_and_times(tmp_path):
    s = scenario(tmp_path, approach={'pad_error_m': [[5, 0], [0, -5]], 'watch_s': 40, 'take_over_at_s': [3, 15]})
    a, b = (rs.plan_run(s, i, i)['approach'] for i in range(2))
    assert a['pad_lat_deg'] > 15.42734419 and b['pad_lon_deg'] < 73.9815321
    assert 3 <= a['take_over_at_s'] <= 15 and a['kill_node_at_s'] is None and a['watch_s'] == 40
    assert rs.plan_run(scenario(tmp_path), 0, 0)['approach'] is None


@pytest.mark.parametrize('bad, word', [
    ({'pad_eror_m': [[0, 0]]}, 'pad_eror_m'), ({'pad_error_m': [5, 0]}, 'pad_error_m'),
    ({'pad_error_m': [[0, 0]], 'take_over_at_s': 5}, 'watch_s'),
])
def test_a_mistake_in_the_approach_is_refused(tmp_path, bad, word):
    with pytest.raises(ValueError, match=word):
        scenario(tmp_path, approach=bad)


def test_which_approach_runs_count(tmp_path):
    s = scenario(tmp_path, approach={'pad_error_m': [[0, 0]], 'watch_s': 40, 'take_over_at_s': 5})
    run, started = rs.plan_run(s, 0, 0), {'states': ['FLY_TO_PAD'], 'refused': []}
    base = {**LANDED, 'outcome': 'no_offboard', 'engaged': None}

    def why_(a, notes, **kw):
        return rs.why_invalid(run, {**base, 'approach': a, **kw}, True, 0, notes)

    assert why_(started, [{'what': 'take over'}]) is None
    assert 'take over' in why_(started, [])
    assert 'never started' in why_(None, [])
    # Our node refused every start: that is our failure, so it must count, even though the pilot gave up early.
    assert why_({'states': [], 'refused': ['no good GPS position']}, [], complete=False, outcome='timeout') is None


def test_our_own_failures_are_not_sorted_out_as_invalid(tmp_path):
    s = scenario(tmp_path, approach={'pad_error_m': [[0, 0]], 'watch_s': 40, 'take_over_at_s': 15})
    run, started = rs.plan_run(s, 0, 0), {'states': ['FLY_TO_PAD'], 'refused': []}
    base = {**LANDED, 'outcome': 'no_offboard', 'engaged': None, 'approach': started}
    # It came down before the pilot was to take over: that ends the watch, so the take-over never happens.
    assert rs.why_invalid(run, {**base, 'touch_speed_m_s': 0.6}, True, 0, []) is None
    assert 'take over' in rs.why_invalid(run, {**base, 'touch_speed_m_s': None}, True, 0, [])
    # The landing node died on the start command, so no approach was ever seen.
    died = [{'what': 'landing node died'}, {'error': 'the pilot gave up'}]
    assert rs.why_invalid(run, {**base, 'approach': None, 'complete': False}, True, 0, died) is None
    assert rs.why_invalid(run, {**base, 'approach': None}, False, 0, died) is not None  # overloaded: still invalid


def test_the_launch_log_tells_when_the_landing_node_died():
    log = '[INFO] [landing_offboard_node-3]: process started with pid [7]\n'
    assert not rs.landing_node_died(log)
    assert not rs.landing_node_died(log + '[ERROR] [MicroXRCEAgent-4]: process has died [pid 8, exit code -2]\n')
    assert rs.landing_node_died(log + '[ERROR] [landing_offboard_node-3]: process has died [pid 7, exit code -11]\n')


def test_the_pad_position_goes_to_the_landing_node_only(tmp_path):
    out = tmp_path / 'params.yaml'
    rs.write_params(LANDING_YAML, {}, str(out), {'pad_lat_deg': 1.5})
    with open(LANDING_YAML) as f:
        want = yaml.safe_load(f)
    want['landing_offboard_node']['ros__parameters']['pad_lat_deg'] = 1.5
    assert yaml.safe_load(out.read_text()) == want


# ---------------------------------------------------------------- events

def test_event_schedule_counts_from_the_state_it_names():
    e = rs.Trigger(state='COMMIT', delay_s=0.5)
    assert e.due({'SEARCH': 100.0, 'TRACK': 110.0}, 200.0) is False
    assert e.due({'SEARCH': 100.0, 'COMMIT': 120.0}, 120.4) is False
    assert e.due({'SEARCH': 100.0, 'COMMIT': 120.0}, 120.5) is True
    assert rs.Trigger(state=None, delay_s=5).due({'SEARCH': 100.0}, 105.0) is True  # from Offboard engaged
    assert rs.Trigger(state=None, delay_s=0).due({}, 105.0) is False


# ---------------------------------------------------------------- processes

def test_stop_ends_the_whole_group_even_if_it_ignores_ctrl_c(tmp_path):
    procs = rs.Processes(str(tmp_path))
    p = procs.start('stubborn', ['bash', '-c', 'trap "" INT TERM; sleep 300 & echo $! > child; wait; sleep 300'],
                    cwd=str(tmp_path))
    child = tmp_path / 'child'
    while not (child.exists() and child.read_text().strip()):
        time.sleep(0.01)
    procs.stop_all(grace_s=0.3)
    assert p.poll() is not None
    with pytest.raises(ProcessLookupError):
        os.kill(int(child.read_text()), 0)


def test_ctrl_c_reaches_a_process_started_from_a_background_job(tmp_path):
    # A script started with `&` ignores SIGINT, and its children inherit that. ros2 bag would then be
    # killed without finishing its file.
    code = (f'import sys, time; sys.path.insert(0, {os.path.dirname(rs.__file__)!r}); import run_scenario as rs\n'
            f'procs = rs.Processes({str(tmp_path)!r})\n'
            'p = procs.start("child", ["bash", "-c", "trap \'echo got INT; exit 0\' INT; echo ready; while :; do sleep 0.05; done"])\n'
            'time.sleep(0.5); procs.stop_all(grace_s=5); sys.exit(p.returncode)')
    ignore = lambda: signal.signal(signal.SIGINT, signal.SIG_IGN)  # noqa: E731
    assert subprocess.run([sys.executable, '-c', code], preexec_fn=ignore, timeout=20).returncode == 0
    assert 'got INT' in (tmp_path / 'child.log').read_text()


def test_it_waits_while_another_simulation_is_running():
    # E.g. the user started one between two runs. PX4 would attach to the wrong world.
    answers = [[(1, 'px4')], [(1, 'px4')], []]
    seen = []
    rs.wait_until_free(lambda: seen.append(1) or answers.pop(0), poll_s=0.0)
    assert len(seen) == 3


def test_running_simulators_are_recognised(tmp_path):
    fake = tmp_path / 'MicroXRCEAgent'
    fake.write_text('#!/bin/sh\nexec sleep 30\n')
    p = subprocess.Popen(['bash', '-c', f'exec -a {fake} sleep 30'])
    try:
        time.sleep(0.2)
        assert (p.pid, 'MicroXRCEAgent') in rs.sim_processes()
    finally:
        p.kill()
        p.wait()
    assert p.pid not in [pid for pid, _ in rs.sim_processes()]


# ---------------------------------------------------------------- the scenarios that ship

def test_all_scenarios_are_there():
    assert sorted(SCENARIOS) == ['s1_nominal', 's2_envelope', 's3_faults', 's4_gust', 's5_node_kill', 's5c_no_6dof',
                                 's7a_approach', 's7b_approach_5m_off', 's7c_approach_30m_off',
                                 's7d_approach_take_over', 's7e_approach_node_kill']


@pytest.mark.parametrize('name', sorted(SCENARIOS))
def test_shipped_scenario_has_the_planned_number_of_runs(name):
    # process.md section 10 asks for 10. The GPS approach has 5 by decision of 2026-12-23.
    assert rs.load_scenario(SCENARIOS[name])['runs'] == (5 if name.startswith('s7') else 10)


def test_shipped_scenarios_have_the_pass_rules_of_the_plan():
    s = {n: rs.load_scenario(p) for n, p in SCENARIOS.items()}
    on_pad = {'outcomes': ['landed_on_pad']}
    assert s['s1_nominal']['pass'] == {**on_pad, 'touchdown_error_max_m': 0.10}
    assert s['s2_envelope']['pass'] == on_pad and s['s4_gust']['pass'] == on_pad
    assert s['s3_faults']['pass'] == {'outcomes': ['landed_on_pad', 'exited'], 'fault_limits': {
        'dropout_stop_s': 0.10, 'degrade_stop_s': 0.25, 'descent_m': [[3.0, 0.30], [1.0, 0.15], [0.4, 0.05]]}}
    assert s['s5_node_kill']['pass'] == {'outcomes': ['offboard_lost'], 'hold_within_s': 1.0}
    assert s['s5c_no_6dof']['pass'] == {'outcomes': ['exited'], 'min_sensor_height_m': 4.7}


def test_shipped_scenarios_are_set_up_as_the_plan_says():
    s = {n: rs.load_scenario(p) for n, p in SCENARIOS.items()}
    yaws = [float(p.split()[5]) for p in s['s1_nominal']['drone_spawn_pose']]
    assert yaws == pytest.approx([0, math.pi / 2, math.pi, 3 * math.pi / 2], abs=1e-3)
    x, y = map(float, s['s2_envelope']['drone_spawn_pose'][0].split()[:2])
    assert math.hypot(x, y) == pytest.approx(9.0) and s['s2_envelope']['takeoff_alt_m'] == 12.0
    assert s['s3_faults']['fault_schedule'] == ['3.0 1 0  1.0 2 0.5  0.4 1 0', '3.0 2 0.5  1.0 1 0  0.4 2 0.5']
    assert s['s3_faults']['sensor_overrides'] == {'degrade_rate_per_s': 0.0}
    gusts = s['s4_gust']['gust']
    assert [g['state'] for g in gusts] == ['TRACK', 'COMMIT']
    assert all(math.hypot(*g['force_n'][:2]) == pytest.approx(8.0) and g['force_n'][2] == 0 and g['duration_s'] == 2.0
               for g in gusts)
    assert isinstance(s['s5_node_kill']['kill_node_at_s'], list)
    assert s['s5c_no_6dof']['sensor_overrides'] == {'outdoor_scale': 0.4}


def test_s7_scenarios_are_set_up_as_the_plan_says():
    s = {n: rs.load_scenario(p) for n, p in SCENARIOS.items() if n.startswith('s7')}
    here = {'pad_error_m': [[0, 0]]}
    on_pad = {'outcomes': ['landed_on_pad'], 'touchdown_error_max_m': 0.10}
    want = {  # seed, approach, pass
        's7a_approach': (700, here, on_pad),
        's7b_approach_5m_off': (720, {'pad_error_m': [[5, 0], [0, 5], [-5, 0], [0, -5]]}, on_pad),
        's7c_approach_30m_off': (740, {'pad_error_m': [[30, 0], [0, 30], [-30, 0], [0, -30]]},
                                 {'outcomes': ['exited'], 'min_sensor_height_m': 8.5, 'nav_state_end': 4}),  # spec 7: in Hold
        's7d_approach_take_over': (760, {**here, 'watch_s': 40, 'take_over_at_s': [3, 15]},
                                   {'outcomes': ['no_offboard'], 'nav_state_end': 5, 'max_commands_after_takeover': 0}),
        's7e_approach_node_kill': (780, {**here, 'watch_s': 45, 'kill_node_at_s': [3, 15]},
                                   {'outcomes': ['no_offboard'], 'nav_state_end': 4, 'final_distance_max_m': 2.0,
                                    'min_sensor_height_m': 8.5}),
    }
    assert {n: (x['seed'], x['approach'], x['pass']) for n, x in s.items()} == want
    for x in s.values():
        assert (x['pad_pose'], x['takeoff_alt_m'], x['timeout_s']) == ('0 0 0.15 0 0 0', 10.0, 200)
        for pose in x['drone_spawn_pose']:
            assert math.hypot(*map(float, pose.split()[:2])) == pytest.approx(60.0)
    yaws = [float(p.split()[5]) for p in s['s7a_approach']['drone_spawn_pose']]
    assert yaws == pytest.approx([0, math.pi / 2, math.pi, 3 * math.pi / 2], abs=1e-3)
    assert len({p.split()[0] + ' ' + p.split()[1] for p in s['s7a_approach']['drone_spawn_pose']}) == 4
