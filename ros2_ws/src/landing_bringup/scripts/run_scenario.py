#!/usr/bin/env python3
"""run_scenario.py — flies a landing scenario many times, without anyone watching (plan Task 12).

    distrobox enter px4
    source ros2_ws/env.sh
    ros2 run landing_bringup run_scenario.py SCENARIO.yaml [--out DIR] [--runs N]

SCENARIO is a file, or the name of one in landing_bringup/config/scenarios (e.g. s1_nominal).
DIR (default: sim_runs/<scenario>) must be new or empty; nothing is ever overwritten. A run takes
about 1.5 minutes. Do not use the computer for anything heavy meanwhile: runs in which PX4 missed
sensor samples do not count and are flown again.

Each run starts everything from zero (world, PX4, sim.launch.py, rosbag, landing_monitor.py), lets
test_pilot.py take off and switch to Offboard (or start the GPS approach), and stops everything when landing_monitor.py is done.
Results: DIR/run_NN/{result.json, run.json, bag/, px4/, *.log}; at the end, summarize.py's verdict.

Scenario keys (a list of poses or schedules is taken in turn, one per run):
  pad_pose, drone_spawn_pose   "x y z roll pitch yaw" (Gazebo ENU, rad); drone_spawn_pose may be a list
  takeoff_alt_m                Offboard is engaged 0.5 m below this
  runs, seed                   the k-th flight uses the sensor-noise seed `seed + k`
  timeout_s                    sim time after which the monitor gives up
  pass                         the pass rule, see summarize.py
  world                        optional: template in kipa_sim/worlds, default kipa_landing
  fault_schedule               optional: "trigger_h_m kind duration_s ...", or a list of them
  gust                         optional: {state, start_s, duration_s, force_n: [x, y, z]} or a list.
                               The force (world ENU) starts start_s after the landing node first
                               enters `state` (without state: after Offboard is engaged).
  kill_node_at_s               optional: kill -9 the landing node this long after Offboard is engaged;
                               [min, max] draws the time at random (from the run's seed)
  approach                     optional: start with the GPS approach instead of Offboard. Keys:
      pad_error_m              error of the pad's coordinates in metres, [[north, east], ...], taken in turn
      watch_s                  optional: no Offboard is expected; stop this long after the approach started
      take_over_at_s           optional: switch PX4 to Return this long after the approach started, as a
                               pilot would; a number, or [min, max] for a random time
      kill_node_at_s           optional: kill -9 the landing node then (likewise). Both need watch_s.
  px4_params                   optional: {NAME: value} for start_px4.sh
  sensor_overrides             optional: {name: value} for fake_kipa_node, over landing.yaml
"""
import argparse
import datetime
import glob
import json
import math
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True  # with --symlink-install, HERE is in the source tree
import summarize  # noqa: E402
from landing_monitor import parse_schedule, write_json  # noqa: E402

REQUIRED = {'pad_pose', 'drone_spawn_pose', 'takeoff_alt_m', 'runs', 'seed', 'timeout_s', 'pass'}
OPTIONAL = {'world': 'kipa_landing', 'fault_schedule': '', 'gust': [], 'kill_node_at_s': None, 'px4_params': {},
            'sensor_overrides': {}, 'approach': None}
APPROACH_KEYS = {'pad_error_m', 'watch_s', 'take_over_at_s', 'kill_node_at_s'}
STATES = {'SEARCH', 'HOMING', 'TRACK', 'COMMIT', 'TOUCHDOWN', 'RECOVER', 'EXIT'}
BAG_TOPICS = ['/falcon/pose6dof', '/landing/state', '/landing/pad_rel', '/fmu/out/vehicle_local_position_v1',
              '/sim/truth/drone_odom', '/kipa_sim/fault_active', '/fmu/in/trajectory_setpoint',
              '/fmu/out/vehicle_status_v1', '/fmu/out/vehicle_land_detected',  # these two for check_landing.py
              '/landing/approach_state', '/fmu/in/vehicle_command']
DRONE_LINK = 'x500_0::base_link'
WORLD_ORIGIN_LAT_LON = 15.42734419, 73.9815321  # <spherical_coordinates> of our worlds


def share(package, *path):
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(package), *path)


def landing_yaml():
    source = os.path.join(HERE, '..', 'config', 'landing.yaml')  # also behind --symlink-install links
    return source if os.path.isfile(source) else share('landing_bringup', 'config', 'landing.yaml')


# ---------------------------------------------------------------- scenario -> runs (no side effects)

def _numbers(text, n, what):
    try:
        v = [float(x) for x in str(text).split()]
    except ValueError:
        v = []
    if len(v) != n or not all(map(math.isfinite, v)):
        raise ValueError(f'{what}: expected {n} numbers, got {text!r}')
    return v


def _time(value, what):
    """A time in a scenario: a number, or [min, max]."""
    if isinstance(value, list) and not (len(value) == 2 and value[0] < value[1]):
        raise ValueError(f'{what}: expected a number or [min, max], got {value}')


def _draw(value, seed):
    return random.Random(seed).uniform(*value) if isinstance(value, list) else value


def _check_approach(a):
    if not isinstance(a, dict) or set(a) - APPROACH_KEYS or 'pad_error_m' not in a:
        raise ValueError(f'approach: needs pad_error_m, and may have {sorted(APPROACH_KEYS - {"pad_error_m"})}; got {a}')
    errors = a['pad_error_m']
    if not (isinstance(errors, list) and errors and all(isinstance(e, list) and len(e) == 2 for e in errors)):
        raise ValueError(f'approach: pad_error_m must be a list of [north, east], got {errors}')
    for key in ('take_over_at_s', 'kill_node_at_s'):
        _time(a.get(key), f'approach: {key}')
        if a.get(key) is not None and a.get('watch_s') is None:
            raise ValueError(f'approach: {key} needs watch_s, too')


def pad_lat_lon(pad_pose, error_ne=(0.0, 0.0)):
    """(latitude, longitude) of the pad in the sim, plus an error in metres north and east. Gazebo uses
    the WGS84 ellipsoid (PX4's sphere would be 0.3 m off after 60 m), and its x is east."""
    east, north = _numbers(pad_pose, 6, 'pad_pose')[:2]
    lat0, lon0 = WORLD_ORIGIN_LAT_LON
    a, e2 = 6378137.0, 0.00669437999014
    w = 1.0 - e2 * math.sin(math.radians(lat0)) ** 2
    meridian, transverse = a * (1.0 - e2) / w ** 1.5, a / math.sqrt(w)  # radii of curvature
    return (lat0 + math.degrees((north + error_ne[0]) / meridian),
            lon0 + math.degrees((east + error_ne[1]) / (transverse * math.cos(math.radians(lat0)))))


def load_scenario(path):
    with open(path) as f:
        raw = yaml.safe_load(f)
    unknown, missing = set(raw) - REQUIRED - set(OPTIONAL), REQUIRED - set(raw)
    if unknown or missing:
        raise ValueError(f'{path}: unknown keys {sorted(unknown)}, missing keys {sorted(missing)}')
    s = {**OPTIONAL, **raw, 'name': os.path.splitext(os.path.basename(path))[0]}
    for key in ('drone_spawn_pose', 'fault_schedule', 'gust'):
        s[key] = s[key] if isinstance(s[key], list) else [s[key]]
    _numbers(s['pad_pose'], 6, 'pad_pose')
    for pose in s['drone_spawn_pose']:
        _numbers(pose, 6, 'drone_spawn_pose')
    for schedule in s['fault_schedule']:
        parse_schedule(schedule)
    for g in s['gust']:
        if set(g) - {'state'} != {'start_s', 'duration_s', 'force_n'}:
            raise ValueError(f'gust: needs start_s, duration_s, force_n (and optionally state), got {sorted(g)}')
        if g.get('state', 'SEARCH') not in STATES:
            raise ValueError(f"gust: unknown state {g['state']!r}")
        if len(g['force_n']) != 3:
            raise ValueError('gust: force_n needs 3 numbers')
    _time(s['kill_node_at_s'], 'kill_node_at_s')
    if s['approach'] is not None:
        _check_approach(s['approach'])
    with open(landing_yaml()) as f:
        known = yaml.safe_load(f)['fake_kipa_node']['ros__parameters']
    if set(s['sensor_overrides']) - set(known):
        raise ValueError(f"sensor_overrides: not in landing.yaml: {sorted(set(s['sensor_overrides']) - set(known))}")
    summarize.check_rule(s['pass'])
    return s


def plan_run(s, slot, attempt):
    """Everything that defines one run. A replacement for an invalid run has the same slot (so the same
    pose and faults) but a new attempt number (so new noise)."""
    seed = s['seed'] + attempt
    approach = None
    if s['approach']:
        a = s['approach']
        error = a['pad_error_m'][slot % len(a['pad_error_m'])]
        lat, lon = pad_lat_lon(s['pad_pose'], error)
        approach = {'pad_error_m': error, 'pad_lat_deg': lat, 'pad_lon_deg': lon, 'watch_s': a.get('watch_s'),
                    'take_over_at_s': _draw(a.get('take_over_at_s'), seed),
                    'kill_node_at_s': _draw(a.get('kill_node_at_s'), seed)}
    return {
        'slot': slot, 'attempt': attempt, 'seed': seed, 'world': s['world'], 'pad_pose': s['pad_pose'],
        'drone_pose': s['drone_spawn_pose'][slot % len(s['drone_spawn_pose'])],
        'fault_schedule': s['fault_schedule'][slot % len(s['fault_schedule'])],
        'gusts': s['gust'],
        'kill_node_at_s': _draw(s['kill_node_at_s'], seed),
        'approach': approach,
        'takeoff_alt_m': s['takeoff_alt_m'], 'timeout_s': s['timeout_s'],
    }


def px4_env(s):
    """start_px4.sh sets and checks these; it also handles values equal to a firmware default."""
    params = {'MIS_TAKEOFF_ALT': float(s['takeoff_alt_m']), **s['px4_params']}
    return {f'PX4_PARAM_{k}': str(v) for k, v in params.items()}


def write_params(landing_yaml, sensor_overrides, out, landing_overrides=None):
    """A full copy of landing.yaml: a file with only our changes would put both nodes on built-in defaults."""
    with open(landing_yaml) as f:
        params = yaml.safe_load(f)
    params['fake_kipa_node']['ros__parameters'].update(sensor_overrides)
    params['landing_offboard_node']['ros__parameters'].update(landing_overrides or {})
    with open(out, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)


def why_invalid(run, result, ekf_ok, gusts_done, notes=()):
    """Why this run says nothing about the landing code, or None. Checked before looking at whether it
    passed, so that bad results cannot be sorted out this way."""
    if result is None:
        return 'no result.json'
    if not ekf_ok or result.get('rtf', 1.0) < 0.95:
        return 'overloaded computer (see ekf.log)'
    if any(n.get('what') == 'landing node died' for n in notes):
        return None  # our failure, whatever else did not happen because of it
    if run['approach']:
        flown, done = result.get('approach') or {}, {n.get('what') for n in notes}
        if not flown.get('states'):
            # Our node refused every start: that is its failure, so the run counts.
            return None if flown.get('refused') else 'the approach was never started (see pilot.log)'
        for key, what in (('take_over_at_s', 'take over'), ('kill_node_at_s', 'kill')):
            # A drone that came down before that ends the watch. That is a result, not a bad run.
            if run['approach'][key] is not None and what not in done and result.get('touch_speed_m_s') is None:
                return f'"{what}" did not happen'
    elif not result.get('engaged'):
        return 'Offboard was never engaged (see pilot.log)'
    if not result.get('complete', True):
        return 'the monitor was stopped early'
    landed = result['outcome'].startswith('landed')
    if landed:
        want = sorted(parse_schedule(run['fault_schedule']))
        got = sorted((f['trigger_h_m'], f['kind']) for f in result['faults'])
        if want and got != want:
            return f'landed, but not every scheduled fault happened: {got}'
        if gusts_done < len(run['gusts']):
            return f"landed, but only {gusts_done} of {len(run['gusts'])} gusts were applied"
    if run['kill_node_at_s'] is not None and result['outcome'] != 'offboard_lost' and landed:
        return 'the node was not killed in flight'
    return None


class Trigger:
    """Due `delay_s` after the landing node first entered `state` (None: after Offboard was engaged)."""

    def __init__(self, state, delay_s):
        self.state, self.delay_s = state or 'SEARCH', delay_s

    def due(self, entered, now):
        return self.state in entered and now >= entered[self.state] + self.delay_s


# ---------------------------------------------------------------- processes

class Processes:
    """Commands in process groups of their own, each with its log; stopped like with Ctrl-C."""

    def __init__(self, log_dir):
        self.log_dir, self.running = log_dir, []

    def start(self, name, cmd, env=None, cwd=None):
        def ctrl_c_works():  # a background job ignores SIGINT, and would pass that on
            signal.signal(signal.SIGINT, signal.SIG_DFL)
        with open(os.path.join(self.log_dir, f'{name}.log'), 'w') as log:
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=cwd,
                                 env={**os.environ, **(env or {})}, start_new_session=True, preexec_fn=ctrl_c_works)
        self.running.append((name, p))
        return p

    def log(self, name):
        try:
            with open(os.path.join(self.log_dir, f'{name}.log'), errors='replace') as f:
                return f.read()
        except FileNotFoundError:
            return ''

    def wait_for(self, name, text, timeout_s):
        """Wait for a line in a log. Raises if that process ends or the time is up."""
        p = dict(self.running)[name]
        deadline = time.monotonic() + timeout_s
        while text not in self.log(name):
            if p.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'{name}: no "{text}" (exit code {p.poll()}), see {self.log_dir}/{name}.log')
            time.sleep(0.1)

    def stop_all(self, grace_s=10.0):
        """The last one started stops first."""
        for _, p in reversed(self.running):
            for sig, wait_s in ((signal.SIGINT, grace_s), (signal.SIGKILL, 5.0)):
                try:
                    os.killpg(p.pid, sig)  # SIGKILL: also what the leader left behind
                except ProcessLookupError:
                    break
                try:
                    p.wait(wait_s)
                except subprocess.TimeoutExpired:
                    pass
        self.running.clear()


def sim_processes():
    """[(pid, name)] of any running simulator, PX4 or agent (also outside this container)."""
    found = []
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            with open(path, 'rb') as f:
                args = f.read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue  # it has just ended
        name = os.path.basename(args.split(' ')[0])
        if name in ('px4', 'MicroXRCEAgent') or args.startswith('gz sim'):
            found.append((int(path.split('/')[2]), name))
    return found


def wait_until_free(find=sim_processes, poll_s=5.0):
    """Between two runs: someone may have started a simulation by hand. PX4 would attach to that world."""
    told = False
    while others := find():
        if not told:
            print(f'  waiting: another simulation is running: {others}', flush=True)
        told = True
        time.sleep(poll_s)


def kill_landing_node(launch):
    """kill -9, as in a crash: only the landing node that our own launch started."""
    for path in glob.glob('/proc/[0-9]*/exe'):
        pid = int(path.split('/')[2])
        try:
            if os.path.basename(os.readlink(path)) == 'landing_offboard_node' and os.getsid(pid) == launch.pid:
                os.kill(pid, signal.SIGKILL)
                return pid
        except OSError:
            continue
    return None


def take_over():
    """Return, as if a pilot had selected it. This does not go through ROS, so every message on
    /fmu/in/vehicle_command after it comes from our node."""
    px4 = os.environ.get('PX4_DIR', os.path.expanduser('~/Code/PX4-Autopilot'))
    r = subprocess.run([os.path.join(px4, 'build', 'px4_sitl_default', 'bin', 'px4-commander'), 'mode', 'auto:rtl'],
                       capture_output=True, text=True, timeout=5)
    if r.returncode != 0:
        raise RuntimeError(f'take over: px4-commander failed: {r.stdout}{r.stderr}')


class Wind:
    """Gusts through Gazebo's ApplyLinkWrench system, sent from here. The `gz topic` command does the
    same, but takes about 0.9 s to start: longer than the drone needs from COMMIT to the pad."""

    def __init__(self, world):
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        from gz.transport13 import Node
        self.Entity, self.EntityWrench, self.node = Entity, EntityWrench, Node()
        self.persistent = self.node.advertise(f'/world/{world}/wrench/persistent', EntityWrench)
        self.clear = self.node.advertise(f'/world/{world}/wrench/clear', Entity)

    def blow(self, force_n):
        m = self.EntityWrench()
        m.entity.name, m.entity.type = DRONE_LINK, self.Entity.LINK
        m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = map(float, force_n)
        return self.persistent.publish(m)

    def stop(self):
        m = self.Entity()
        m.name, m.type = DRONE_LINK, self.Entity.LINK
        return self.clear.publish(m)


# ---------------------------------------------------------------- one run

def read_events(log_text):
    """({state: sim time it was first entered}, newest event) from landing_monitor.py's output."""
    entered, last = {}, None
    for line in log_text.splitlines():
        if line.startswith('EVENT {') and line.endswith('}'):
            last = json.loads(line[len('EVENT '):])
            entered.setdefault(last['state'], last['t'])
    return entered, last


def landing_node_died(launch_log):
    """Before we stopped or killed it."""
    return re.search(r'\[landing_offboard_node-\d+\]: process has (died|finished)', launch_log) is not None


def fly(run, s, out):
    """One flight; returns (gusts done, log of what was done to it)."""
    procs = Processes(out)
    done, notes = 0, []
    try:
        params = os.path.join(out, 'params.yaml')
        a = run['approach'] or {}
        write_params(landing_yaml(), s['sensor_overrides'], params,
                     {k: a[k] for k in ('pad_lat_deg', 'pad_lon_deg') if a})
        procs.start('world', [share('kipa_sim', 'scripts', 'start_world.sh'),
                              share('kipa_sim', 'worlds', f"{run['world']}.sdf.in"), run['pad_pose'], run['drone_pose']])
        procs.start('px4', [share('landing_bringup', 'scripts', 'start_px4.sh'), '--headless'],
                    env={**px4_env(s), 'PX4_RUN_DIR': os.path.join(out, 'px4')})
        procs.wait_for('px4', 'PX4 is ready', 150)
        cmd = ['ros2', 'launch', 'landing_bringup', 'sim.launch.py', f"pad_pose:={run['pad_pose']}",
               f"seed:={run['seed']}", f'params_file:={params}']
        if run['fault_schedule']:
            cmd.append(f"fault_schedule:={run['fault_schedule']}")
        launch = procs.start('launch', cmd)
        procs.wait_for('launch', 'fake Kipa:', 30)
        procs.wait_for('launch', 'landing_offboard:', 30)
        procs.start('bag', ['ros2', 'bag', 'record', '-o', os.path.join(out, 'bag'), *BAG_TOPICS])
        monitor = procs.start('monitor', [
            sys.executable, '-u', os.path.join(HERE, 'landing_monitor.py'), '--out', os.path.join(out, 'result.json'),
            '--pad-pose', run['pad_pose'], '--fault-schedule', run['fault_schedule'], '--timeout-s', str(run['timeout_s']),
            *(['--watch-s', str(a['watch_s'])] if a.get('watch_s') is not None else [])])
        procs.wait_for('monitor', 'watching', 30)
        procs.wait_for('bag', 'Recording...', 30)
        pilot = procs.start('pilot', [sys.executable, '-u', os.path.join(HERE, 'test_pilot.py'),
                                      '--takeoff-alt-m', str(run['takeoff_alt_m']), *(['--approach'] if a else [])])
        wind = Wind(run['world']) if run['gusts'] else None

        # What happens to the drone, in order. Times are sim time; real time runs equally fast.
        todo = []
        for g in run['gusts']:
            t = g['start_s'], g.get('state')
            todo.append((Trigger(t[1], t[0]), 'gust', g))
            todo.append((Trigger(t[1], t[0] + g['duration_s']), 'gust ends', g))
        if run['kill_node_at_s'] is not None:
            todo.append((Trigger(None, run['kill_node_at_s']), 'kill', None))
        for key, what in (('take_over_at_s', 'take over'), ('kill_node_at_s', 'kill')):
            if a.get(key) is not None:
                todo.append((Trigger('FLY_TO_PAD', a[key]), what, None))
        deadline = time.monotonic() + run['timeout_s'] + 30
        offset = seen = None
        while monitor.poll() is None:
            if time.monotonic() > deadline:
                raise RuntimeError('the monitor did not finish')
            if pilot.poll():
                raise RuntimeError('the pilot gave up: ' + procs.log('pilot').strip().splitlines()[-1])
            entered, last = read_events(procs.log('monitor'))
            if last and last != seen:
                seen, offset = last, time.monotonic() - last['t']
            for item in list(todo):
                trigger, what, g = item
                if offset is None or not trigger.due(entered, time.monotonic() - offset):
                    continue
                todo.remove(item)
                if what == 'gust':
                    wind.blow(g['force_n'])
                elif what == 'gust ends':
                    wind.stop()
                    done += 1
                elif what == 'take over':
                    take_over()
                elif not kill_landing_node(launch):
                    raise RuntimeError('found no landing node to kill')
                notes.append({'t': time.monotonic() - offset, 'what': what})
            time.sleep(0.005)
    except RuntimeError as e:
        notes.append({'error': str(e)})
        print(f'  {e}', flush=True)
    finally:
        if landing_node_died(procs.log('launch')) and not any(n.get('what') == 'kill' for n in notes):
            notes.append({'what': 'landing node died'})
        procs.stop_all()
    return done, notes


def flight_log_ok(out):
    """Did PX4 get all its sensor samples? (tools/sitl_headless/check_ekf_gaps.py)"""
    logs = glob.glob(os.path.join(out, 'px4', 'log', '*', '*.ulg'))
    tool = os.path.join(os.environ['KIPA_REPO'], 'tools', 'sitl_headless', 'check_ekf_gaps.py')
    if not logs:
        return False
    r = subprocess.run([sys.executable, tool, *logs], capture_output=True, text=True)
    with open(os.path.join(out, 'ekf.log'), 'w') as f:
        f.write(r.stdout + r.stderr)
    return r.returncode == 0


def git(*args):
    r = subprocess.run(['git', '-C', os.environ['KIPA_REPO'], *args], capture_output=True, text=True)
    return r.stdout.strip()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario')
    ap.add_argument('--out')
    ap.add_argument('--runs', type=int, help='instead of the number in the scenario')
    a = ap.parse_args()
    if 'KIPA_REPO' not in os.environ:
        sys.exit('run_scenario.py: source ros2_ws/env.sh first')
    path = a.scenario if os.path.isfile(a.scenario) else share('landing_bringup', 'config', 'scenarios',
                                                               a.scenario + '.yaml')
    try:
        s = load_scenario(path)
    except (OSError, ValueError) as e:
        sys.exit(f'run_scenario.py: {e}')
    n = a.runs or s['runs']
    out = os.path.abspath(a.out or os.path.join(os.environ['KIPA_REPO'], 'sim_runs', s['name']))
    if os.path.isdir(out) and os.listdir(out):
        sys.exit(f'run_scenario.py: {out} is not empty. Choose another --out, or delete it yourself.')
    others = sim_processes()
    if others:  # PX4 would attach to that world, and the agent's port is taken
        sys.exit(f'run_scenario.py: a simulation is already running: {others}. Stop it first.')
    os.makedirs(out, exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))   # so that everything is stopped then, too
    signal.signal(signal.SIGINT, signal.default_int_handler)  # also when started as a background job
    os.environ['ROS_LOG_DIR'] = os.path.join(out, 'roslog')
    shutil.copy(path, os.path.join(out, 'scenario.yaml'))
    with open(os.path.join(out, 'scenario.yaml'), 'a') as f:
        f.write(f"\nname: {s['name']}\n")
    dirty = git('status', '--porcelain', '--untracked-files=no', '--', 'ros2_ws/src')
    write_json(os.path.join(out, 'meta.json'), {
        'commit': git('rev-parse', '--short', 'HEAD') + ('+changes' if dirty else ''),
        'date': datetime.datetime.now().isoformat(timespec='minutes'), 'runs': n})

    slots, attempt, limit = list(range(n)), 0, n + max(3, n // 2)
    while slots and attempt < limit:
        run = plan_run(s, slots[0], attempt)
        run_dir = os.path.join(out, f'run_{attempt:02d}')
        os.makedirs(run_dir)
        wait_until_free()
        t0 = time.monotonic()
        gusts_done, notes = fly(run, s, run_dir)
        result = summarize.load(os.path.join(run_dir, 'result.json'))
        invalid = why_invalid(run, result, flight_log_ok(run_dir), gusts_done, notes)
        done = {**run, 'invalid': invalid, 'notes': notes}
        write_json(os.path.join(run_dir, 'run.json'), done)
        if not invalid:
            slots.pop(0)
        reasons = summarize.judge_run(done, result, s['pass'])
        print(f"{s['name']} run_{attempt:02d} ({n - len(slots)}/{n} valid, {time.monotonic() - t0:.0f} s): "
              f"{(result or {}).get('outcome', 'no result')} "
              f"{summarize.cm((result or {}).get('touchdown_error_m'))} cm "
              f"{f'INVALID: {invalid}' if invalid else ('FAIL: ' + '; '.join(reasons) if reasons else 'ok')}", flush=True)
        attempt += 1
    if slots:
        print(f'gave up after {attempt} runs: too many were invalid', flush=True)
    print()
    return summarize.main([out])


if __name__ == '__main__':
    sys.exit(main())
