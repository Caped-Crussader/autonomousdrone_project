"""summarize.py: the pass rules of plan Task 12 on hand-made results."""
import copy
import json
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import summarize  # noqa: E402
from summarize import judge  # noqa: E402

LANDED = {'outcome': 'landed_on_pad', 'touchdown_error_m': 0.02, 'crashed': False, 'faults': [],
          'min_sensor_height_m': 0.1, 'offboard_loss': None}
S1 = {'outcomes': ['landed_on_pad'], 'touchdown_error_max_m': 0.10}
S3 = {'outcomes': ['landed_on_pad', 'exited'], 'fault_limits': {
    'dropout_stop_s': 0.10, 'degrade_stop_s': 0.25,
    'descent_m': [[3.0, 0.30], [1.0, 0.15], [0.4, 0.05]]}}
S5 = {'outcomes': ['offboard_lost'], 'hold_within_s': 1.0}
S5C = {'outcomes': ['exited'], 'min_sensor_height_m': 4.7}


def result(**kw):
    return {**copy.deepcopy(LANDED), **kw}


def fault(**kw):
    return {'trigger_h_m': 3.0, 'kind': 1, 'descent_stop_s': 0.10, 'descent_resumed': False, 'descent_m': 0.19,
            'duration_s': 3.0, 'ended_by': 'cleared', **kw}


def test_s1_landing():
    assert judge(result(), S1) == []
    assert 'touchdown error' in judge(result(touchdown_error_m=0.10), S1)[0]
    assert 'landed_off_pad' in judge(result(outcome='landed_off_pad', touchdown_error_m=0.05), S1)[0]
    assert judge(result(outcome='timeout', touchdown_error_m=None), S1)


def test_a_crash_never_passes():
    assert judge(result(crashed=True), S1) == ['crashed']


def test_s3_limits():
    ok = [fault(), fault(trigger_h_m=1.0, kind=2, descent_stop_s=0.06, descent_m=0.05),
          fault(trigger_h_m=0.4, descent_m=0.02)]
    assert judge(result(faults=ok), S3) == []


@pytest.mark.parametrize('bad, word', [
    (fault(descent_stop_s=0.26), 'stopped'),
    (fault(kind=2, descent_stop_s=0.11), 'stopped'),
    (fault(descent_stop_s=None), 'stopped'),
    (fault(descent_resumed=True), 'again'),
    (fault(descent_m=0.31), 'lost'),
    (fault(trigger_h_m=1.0, descent_m=0.16), 'lost'),
    (fault(trigger_h_m=0.4, descent_m=0.06), 'lost'),
])
def test_s3_every_limit_is_checked(bad, word):
    (reason,) = judge(result(faults=[fault(), bad]), S3)
    assert word in reason


def test_s3_commit_within_the_reaction_time_is_not_a_late_reaction():
    # The interval ends at COMMIT. If that is earlier than the limit, the limit was not exceeded.
    assert judge(result(faults=[fault(trigger_h_m=0.4, descent_stop_s=None, descent_m=0.01, duration_s=0.10,
                                      ended_by='COMMIT')]), S3) == []
    assert judge(result(faults=[fault(trigger_h_m=0.4, descent_stop_s=None, descent_m=0.01, duration_s=0.30,
                                      ended_by='COMMIT')]), S3)


def test_s5_hold():
    loss = {'state': 'TRACK', 'hold_after_s': 0.6, 'height_lost_m': 0.3}
    assert judge(result(outcome='offboard_lost', offboard_loss=loss, nav_state_end=4), S5) == []
    assert judge(result(outcome='offboard_lost', offboard_loss={**loss, 'hold_after_s': 1.1}, nav_state_end=4), S5)
    assert judge(result(outcome='offboard_lost', offboard_loss={**loss, 'hold_after_s': None}, nav_state_end=4), S5)
    assert judge(result(outcome='offboard_lost', offboard_loss=loss, nav_state_end=17), S5)
    assert judge(result(outcome='offboard_lost', offboard_loss=loss, nav_state_end=4, crashed=True), S5) == ['crashed']


def test_s5_a_node_that_died_by_itself_is_a_failure(tmp_path):
    # S5 accepts offboard_lost, so a crash of the landing node itself would look like a success.
    died = result(outcome='offboard_lost', touchdown_error_m=None, nav_state_end=4,
                  offboard_loss={'state': 'TRACK', 'h_sensor_m': 2.0, 'hold_after_s': 0.6, 'height_lost_m': 0.3})
    killed = {'kill_node_at_s': 10.0, 'notes': [{'t': 60.0, 'what': 'kill'}]}
    alone = {'kill_node_at_s': 10.0, 'notes': []}
    s = write_runs(tmp_path, [(died, killed), (died, alone)], 2, S5)
    assert [r['reasons'] for r in s['rows']] == [[], ['the landing node died by itself']]


def test_s5c_height():
    assert judge(result(outcome='exited', touchdown_error_m=None, min_sensor_height_m=4.8), S5C) == []
    assert judge(result(outcome='exited', touchdown_error_m=None, min_sensor_height_m=4.69), S5C)


def test_s7_rules():
    d = {'outcomes': ['no_offboard'], 'nav_state_end': 5, 'max_commands_after_takeover': 0}
    ok = result(outcome='no_offboard', nav_state_end=5, takeover={'t': 9.0, 'nav_state': 5, 'commands_after': 0})
    assert judge(ok, d) == []
    assert judge({**ok, 'nav_state_end': 4}, d) and judge({**ok, 'takeover': None}, d)
    assert judge({**ok, 'takeover': {**ok['takeover'], 'commands_after': 1}}, d)
    e = {'outcomes': ['no_offboard'], 'final_distance_max_m': 2.0}
    assert judge({**ok, 'final_distance_m': 1.9}, e) == [] and judge({**ok, 'final_distance_m': 2.1}, e)


def test_s7d_a_dead_landing_node_does_not_pass_as_a_silent_one():
    # It sends no commands after the take-over either.
    d = {'outcomes': ['no_offboard'], 'max_commands_after_takeover': 0}
    r = result(outcome='no_offboard', takeover={'t': 9.0, 'nav_state': 5, 'commands_after': 0},
               approach={'states': ['FLY_TO_PAD', 'OFF'], 'end_reason': 'PX4 is not in Hold any more', 'refused': []})
    assert summarize.judge_run({'notes': [{'what': 'take over'}]}, r, d) == []
    r['approach'] = {'states': ['FLY_TO_PAD'], 'end_reason': None, 'refused': []}
    assert 'did not end the approach' in summarize.judge_run({'notes': [{'what': 'take over'}]}, r, d)[0]


def test_an_approach_that_ended_by_itself_tests_no_take_over_and_no_kill():
    # The planned event then hits a drone that just hovers: nothing is left that could go wrong.
    d = {'outcomes': ['no_offboard']}
    a = {'states': ['FLY_TO_PAD', 'OFF'], 'end_reason': 'no good GPS position any more', 'refused': [], 't_end': 5.0}
    r = result(outcome='no_offboard', takeover={'t': 14.5, 'nav_state': 5, 'commands_after': 0}, approach=a)
    assert 'before the take-over' in summarize.judge_run({'notes': [{'what': 'take over'}]}, r, d)[0]
    r['approach'] = {**a, 'end_reason': 'PX4 is not in Hold any more', 't_end': 14.49}  # the two messages can swap
    assert summarize.judge_run({'notes': [{'what': 'take over'}]}, r, d) == []
    r = result(outcome='no_offboard', takeover=None, approach=a)
    assert 'before the landing node was killed' in summarize.judge_run({'notes': [{'what': 'kill'}]}, r, d)[0]
    r['approach'] = {**a, 'states': ['FLY_TO_PAD'], 'end_reason': None, 't_end': None}
    assert summarize.judge_run({'notes': [{'what': 'kill'}]}, r, d) == []


def test_a_landing_node_that_died_by_itself_always_fails():
    r = result(outcome='timeout', approach=None)
    reasons = summarize.judge_run({'notes': [{'what': 'landing node died'}]}, r, {'outcomes': ['timeout']})
    assert reasons == ['the landing node died by itself']


def test_an_unknown_rule_is_an_error():
    with pytest.raises(ValueError, match='touchdown_eror_max_m'):
        judge(result(), {'outcomes': ['landed_on_pad'], 'touchdown_eror_max_m': 0.1})


# ---------------------------------------------------------------- a whole output directory

def write_runs(tmp_path, runs, n, rule=S1):
    (tmp_path / 'scenario.yaml').write_text(yaml.safe_dump({'name': 's1_nominal', 'runs': n, 'pass': rule}))
    (tmp_path / 'meta.json').write_text(json.dumps({'commit': 'abc1234', 'date': '2026-12-22', 'runs': n}))
    for i, (r, run) in enumerate(runs):
        d = tmp_path / f'run_{i:02d}'
        d.mkdir()
        if r is not None:
            (d / 'result.json').write_text(json.dumps(r))
        (d / 'run.json').write_text(json.dumps({'slot': i, 'seed': i, 'invalid': None, **run}))
    return summarize.summarize(str(tmp_path))


def test_all_runs_pass(tmp_path):
    s = write_runs(tmp_path, [(result(), {}), (result(touchdown_error_m=0.06), {})], 2)
    assert s['pass'] is True
    assert s['valid'] == 2 and s['failed'] == 0 and s['invalid'] == 0
    assert s['outcomes'] == {'landed_on_pad': 2}
    assert s['error_mean_m'] == pytest.approx(0.04) and s['error_max_m'] == pytest.approx(0.06)


def test_one_bad_run_fails_the_scenario(tmp_path):
    s = write_runs(tmp_path, [(result(), {}), (result(touchdown_error_m=0.2), {})], 2)
    assert s['pass'] is False and s['failed'] == 1


def test_an_invalid_run_counts_neither_way_but_its_replacement_is_needed(tmp_path):
    bad = result(touchdown_error_m=0.2)
    s = write_runs(tmp_path, [(result(), {}), (bad, {'invalid': 'overloaded'})], 2)
    assert s['pass'] is False and s['failed'] == 0 and s['invalid'] == 1 and s['valid'] == 1


def test_invalid_runs_with_enough_replacements_pass(tmp_path):
    bad = result(touchdown_error_m=0.2)
    s = write_runs(tmp_path, [(result(), {}), (bad, {'invalid': 'overloaded'}), (result(), {})], 2)
    assert s['pass'] is True and s['invalid'] == 1


def test_a_run_without_a_result_is_not_passed_over_in_silence(tmp_path):
    s = write_runs(tmp_path, [(result(), {}), (None, {})], 1)
    assert s['pass'] is False


def test_command_line(tmp_path, capsys):
    write_runs(tmp_path, [(result(), {}), (result(touchdown_error_m=0.2), {})], 2)
    assert summarize.main([str(tmp_path)]) == 1
    out = capsys.readouterr().out
    assert 'FAIL' in out and 'touchdown error' in out and 'run_01' in out and '1/2' in out
