#!/usr/bin/env python3
"""summarize.py — pass or fail, from the output of run_scenario.py (plan Task 12).

    ros2 run landing_bringup summarize.py sim_runs/s1_nominal [more directories ...]

For each directory: one line per run, then the verdict. At the end, one Markdown table of all.
The pass rule is the `pass:` section of the scenario, taken from the copy in the directory:

  outcomes               the outcomes that are allowed
  touchdown_error_max_m  the error must be below this
  min_sensor_height_m    the sensor must never have been lower than this above the pad (Offboard on)
  hold_within_s          PX4 must be in Hold this soon after the last setpoint, and stay there
  nav_state_end          PX4's mode at the end must be this (4 Hold, 5 Return)
  max_commands_after_takeover  at most this many PX4 commands after another mode was selected during the
                         approach. No take-over at all fails, too.
  final_distance_max_m   true horizontal distance to the pad centre at the end
  fault_limits           for every injected fault: dropout_stop_s / degrade_stop_s (until the descent
                         command ends; it must not come back) and descent_m [[trigger_h_m, limit], ...]

A crash always fails. A scenario passes when no valid run failed and there are as many valid runs as
the scenario asks for. An invalid run (run_scenario.py says why) counts neither way: its reasons do
not depend on whether the landing was good, and it is listed.

Exit code 0: everything passed.
"""
import collections
import glob
import json
import os
import sys

import yaml

DROPOUT = 2
SAME_TIME_S = 0.1  # PX4's status and our node's answer to it can reach the monitor in either order
RULE_KEYS = {'outcomes', 'touchdown_error_max_m', 'min_sensor_height_m', 'hold_within_s', 'fault_limits',
             'nav_state_end', 'max_commands_after_takeover', 'final_distance_max_m'}
FAULT_KEYS = {'dropout_stop_s', 'degrade_stop_s', 'descent_m'}


def check_rule(rule):
    if not isinstance(rule, dict) or not rule.get('outcomes'):
        raise ValueError('pass: needs at least `outcomes`')
    unknown = (set(rule) - RULE_KEYS) | (set(rule.get('fault_limits', {})) - FAULT_KEYS)
    if unknown:
        raise ValueError(f'pass: unknown rule {sorted(unknown)}')
    if 'fault_limits' in rule and set(rule['fault_limits']) != FAULT_KEYS:
        raise ValueError(f'pass: fault_limits needs {sorted(FAULT_KEYS)}')


def judge_fault(f, limits):
    name = f"fault at {f['trigger_h_m']} m (kind {f['kind']})"
    reasons = []
    stop_limit = limits['dropout_stop_s' if f['kind'] == DROPOUT else 'degrade_stop_s']
    # Never stopped: only a violation if the fault lasted longer than the limit. It can end earlier
    # in COMMIT, which the controller may enter on the last good samples of a DEGRADE.
    stop = f['descent_stop_s'] if f['descent_stop_s'] is not None else f['duration_s']
    if stop > stop_limit:
        reasons.append(f'{name}: descent stopped after {stop:.3f} s (limit {stop_limit} s)')
    if f['descent_resumed']:
        reasons.append(f'{name}: descended again during the fault')
    descent_limit = dict(map(tuple, limits['descent_m']))[f['trigger_h_m']]
    if f['descent_m'] > descent_limit:
        reasons.append(f"{name}: lost {f['descent_m']:.3f} m (limit {descent_limit} m)")
    return reasons


def judge(result, rule):
    """The reasons why this run fails; [] = passed."""
    check_rule(rule)
    reasons = []
    if result['outcome'] not in rule['outcomes']:
        reasons.append(f"outcome {result['outcome']}")
    if result.get('crashed'):
        reasons.append('crashed')
    error, limit = result.get('touchdown_error_m'), rule.get('touchdown_error_max_m')
    if limit is not None and error is not None and not error < limit:
        reasons.append(f'touchdown error {error:.3f} m (limit {limit} m)')
    limit = rule.get('min_sensor_height_m')
    if limit is not None and not (result.get('min_sensor_height_m') or 0.0) >= limit:
        reasons.append(f"sensor came down to {result.get('min_sensor_height_m')} m (limit {limit} m)")
    limit = rule.get('hold_within_s')
    if limit is not None:
        hold = (result.get('offboard_loss') or {}).get('hold_after_s')
        if hold is None or hold > limit:
            reasons.append(f'Hold after {hold} s (limit {limit} s)')
        elif result.get('nav_state_end') != 4:
            reasons.append(f"Hold did not last (nav_state {result.get('nav_state_end')})")
    want, nav = rule.get('nav_state_end'), result.get('nav_state_end')
    if want is not None and nav != want:
        reasons.append(f'PX4 ended in nav_state {nav} (should be {want})')
    limit = rule.get('max_commands_after_takeover')
    if limit is not None:
        takeover = result.get('takeover')
        if not takeover:
            reasons.append('no take-over was seen')
        elif takeover['commands_after'] > limit:
            reasons.append(f"{takeover['commands_after']} commands after the take-over (limit {limit})")
    limit, distance = rule.get('final_distance_max_m'), result.get('final_distance_m')
    if limit is not None and (distance is None or not distance <= limit):
        reasons.append(f'ended {distance} m from the pad (limit {limit} m)')
    if 'fault_limits' in rule:
        for f in result.get('faults', []):
            reasons += judge_fault(f, rule['fault_limits'])
    return reasons


def judge_run(run, result, rule):
    """judge(), knowing from run.json what was done to the drone."""
    if not result:
        return ['no result.json']
    reasons = judge(result, rule)
    killed = any(n.get('what') == 'kill' for n in run.get('notes', []))
    died = any(n.get('what') == 'landing node died' for n in run.get('notes', []))
    if died or (result['outcome'] == 'offboard_lost' and not killed):  # S5 would take it for the planned kill
        reasons.append('the landing node died by itself')
    approach, takeover = result.get('approach') or {}, result.get('takeover')
    if takeover and not killed and approach.get('end_reason') is None:
        # A dead node sends no commands either.
        reasons.append('the landing node did not end the approach after the take-over')
    # An approach that ended by itself leaves a hovering drone: the planned event then tests nothing.
    if takeover and approach.get('t_end') is not None and approach['t_end'] < takeover['t'] - SAME_TIME_S:
        reasons.append(f"the approach ended before the take-over: {approach['end_reason']}")
    if killed and approach.get('end_reason') is not None:
        reasons.append(f"the approach ended before the landing node was killed: {approach['end_reason']}")
    return reasons


def load(path):
    try:
        with open(path) as f:
            return json.load(f)
    except FileNotFoundError:
        return None


def summarize(directory):
    with open(os.path.join(directory, 'scenario.yaml')) as f:
        scenario = yaml.safe_load(f)
    rows = []
    for d in sorted(glob.glob(os.path.join(directory, 'run_*'))):
        run, result = load(os.path.join(d, 'run.json')) or {}, load(os.path.join(d, 'result.json'))
        invalid = run.get('invalid') if run else 'run.json is missing (interrupted?)'
        reasons = judge_run(run, result, scenario['pass'])
        rows.append({'run': os.path.basename(d), 'spec': run, 'result': result or {}, 'invalid': invalid,
                     'reasons': reasons})
    valid = [r for r in rows if not r['invalid']]
    failed = [r for r in valid if r['reasons']]
    errors = [r['result']['touchdown_error_m'] for r in valid if r['result'].get('touchdown_error_m') is not None]
    meta = load(os.path.join(directory, 'meta.json')) or {}
    wanted = meta.get('runs', scenario['runs'])
    return {
        'name': scenario['name'], 'rows': rows, 'meta': meta, 'runs': wanted,
        'valid': len(valid), 'failed': len(failed), 'invalid': len(rows) - len(valid),
        'pass': not failed and len(valid) >= wanted,
        'outcomes': dict(collections.Counter(r['result'].get('outcome', 'none') for r in valid)),
        'error_mean_m': sum(errors) / len(errors) if errors else None,
        'error_max_m': max(errors) if errors else None,
    }


def cm(metres):
    return '-' if metres is None else f'{metres * 100:.1f}'


def details(r):
    """What is worth seeing in this run beyond its outcome."""
    out = []
    for f in r['result'].get('faults', []):
        stop = f['descent_stop_s']
        height = f"{f['h_sensor_m']:.1f}" if f['trigger_h_m'] is None else f['trigger_h_m']
        out.append(f"{height}m/{'DROP' if f['kind'] == DROPOUT else 'DEGR'} "
                   f"{'never' if stop is None else f'{stop * 1000:.0f}ms'} {f['descent_m'] * 100:.1f}cm")
    loss = r['result'].get('offboard_loss')
    if loss:
        hold = loss['hold_after_s']
        out.append(f"killed in {loss['state']} at {loss['h_sensor_m']:.2f} m, Hold after "
                   f"{'never' if hold is None else f'{hold:.2f} s'}, lost {loss['height_lost_m']:.2f} m")
    approach, takeover = r['result'].get('approach'), r['result'].get('takeover')
    if approach and approach['t'] is not None:
        out.append(f"approach from {approach['xy_m']:.0f} m: {approach['end_reason'] or 'not ended'}")
    if r['result'].get('outcome') == 'no_offboard':
        out.append(f"at the end {r['result']['final_distance_m']:.1f} m from the pad, nav_state "
                   f"{r['result']['nav_state_end']}")
    if takeover:
        out.append(f"{takeover['commands_after']} commands after the take-over")
    if 'exited' == r['result'].get('outcome'):
        out.append(f"lowest {r['result']['min_sensor_height_m']:.2f} m")
    return '; '.join(out)


def print_runs(s):
    print(f"{s['name']}: commit {s['meta'].get('commit', '?')}, {s['meta'].get('date', '?')}")
    for r in s['rows']:
        verdict = f"INVALID ({r['invalid']})" if r['invalid'] else ('FAIL' if r['reasons'] else 'ok')
        print(f"  {r['run']}  seed {r['spec'].get('seed', '?')}  {r['result'].get('outcome', '-'):14s} "
              f"{cm(r['result'].get('touchdown_error_m')):>5s} cm  {verdict:4s}  {details(r)}")
        for reason in r['reasons']:
            print(f'          - {reason}')
    print(f"  {'PASS' if s['pass'] else 'FAIL'}: {s['valid'] - s['failed']}/{s['runs']} runs passed, "
          f"{s['failed']} failed, {s['invalid']} invalid\n")


def print_table(summaries):
    print('| Scenario | Result | Passed | Failed | Invalid | Outcomes | Touchdown error mean / max (cm) | Commit |')
    print('|---|---|---|---|---|---|---|---|')
    for s in summaries:
        outcomes = ', '.join(f'{n} {o}' for o, n in sorted(s['outcomes'].items())) or '-'
        print(f"| {s['name']} | {'**PASS**' if s['pass'] else '**FAIL**'} | {s['valid'] - s['failed']}/{s['runs']} | "
              f"{s['failed']} | {s['invalid']} | {outcomes} | {cm(s['error_mean_m'])} / {cm(s['error_max_m'])} | "
              f"{s['meta'].get('commit', '?')} |")


def main(argv):
    if not argv or argv[0].startswith('-'):
        print(__doc__)
        return 2
    summaries = [summarize(d) for d in argv]
    for s in summaries:
        print_runs(s)
    print_table(summaries)
    return 0 if all(s['pass'] for s in summaries) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
