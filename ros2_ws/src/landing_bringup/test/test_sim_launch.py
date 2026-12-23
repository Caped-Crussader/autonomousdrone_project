#!/usr/bin/env python3
"""sim.launch.py and landing.yaml, end to end: `ros2 launch` starts the real nodes, and their
parameters are read back over ROS. No Gazebo or PX4 is needed. MicroXRCEAgent is replaced by a
stand-in, and the ROS domain and Gazebo partition are private, so a running sim is not disturbed.

Usage: test_sim_launch.py PKG_DIR [PART]   (environment: ros2_ws/env.sh sourced, workspace built)
Without PART, all parts run at the same time, each in a process and ROS domain of its own.
"""
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

PKG = sys.argv[1]
LAUNCH = os.path.join(PKG, 'launch', 'sim.launch.py')
YAML = os.path.join(PKG, 'config', 'landing.yaml')
FAKE, LANDING, BRIDGE = 'fake_kipa_node', 'landing_offboard_node', 'kipa_sim_bridge'
fails = []


def check(name, ok, detail=''):
    if not ok:
        fails.append(f'{name} {detail}'.rstrip())


def same(a, b):
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, bool) or isinstance(b, bool) or isinstance(a, str) or isinstance(b, str):
        return a == b
    return a is not None and b is not None and math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-12)


def get_params(client_node, node, names, alive, timeout_s=15.0):
    """{name: value} of a running node; {} if it never answers. Gives up at once if not alive()."""
    cli = client_node.create_client(GetParameters, f'/{node}/get_parameters')
    try:
        deadline = time.monotonic() + timeout_s
        while not cli.wait_for_service(timeout_sec=0.2):
            if not alive() or time.monotonic() > deadline:
                return {}
        fut = cli.call_async(GetParameters.Request(names=list(names)))
        rclpy.spin_until_future_complete(client_node, fut, timeout_sec=timeout_s)
        res = fut.result()
        return dict(zip(names, map(parameter_value_to_python, res.values))) if res and res.values else {}
    finally:
        client_node.destroy_client(cli)


class Running:
    """A command in its own process group: stopped with Ctrl-C (SIGINT), its output kept."""

    def __init__(self, cmd, env, log):
        self.log = log
        with open(log, 'w') as f:
            self.p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        try:
            os.killpg(self.p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass  # it died by itself; the log says why
        try:
            rc = self.p.wait(20)
        except subprocess.TimeoutExpired:
            rc = 'did not stop within 20 s'
        try:
            os.killpg(self.p.pid, signal.SIGKILL)  # whatever is left of the group
        except ProcessLookupError:
            pass
        with open(self.log) as f:
            return rc, f.read()


class Bench:
    """A private ROS domain and Gazebo partition, a stand-in agent, and landing.yaml as read."""

    def __init__(self, tmp, part):
        self.tmp = tmp
        agent = os.path.join(tmp, 'MicroXRCEAgent')
        with open(agent, 'w') as f:
            f.write('#!/bin/sh\necho "STAND-IN AGENT args: $*"\nexec sleep infinity\n')
        os.chmod(agent, 0o755)
        domain = 100 + (os.getppid() * len(PARTS) + list(PARTS).index(part)) % 100
        os.environ.update(PATH=f'{tmp}:{os.environ["PATH"]}', ROS_DOMAIN_ID=str(domain),
                          GZ_PARTITION=f'test_sim_launch_{os.getpid()}', ROS_LOG_DIR=os.path.join(tmp, 'roslog'),
                          ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PYTHONUNBUFFERED='1',
                          PYTHONDONTWRITEBYTECODE='1')  # no __pycache__ in the source tree
        rclpy.init(domain_id=domain)
        self.node = rclpy.create_node('test_sim_launch')
        with open(YAML) as f:
            self.conf = yaml.safe_load(f)
        self.y = {n: self.conf.get(n, {}).get('ros__parameters', {}) for n in (FAKE, LANDING)}

    def run(self, *cmd):
        self.running = Running(list(cmd), dict(os.environ), os.path.join(self.tmp, 'run.log'))
        return self.running

    def params(self, node, names):
        return get_params(self.node, node, names, lambda: self.running.p.poll() is None)

    def differences(self, node, want):
        """{name: (value in the running node, value wanted)} where they differ; all if it is silent."""
        got = self.params(node, want)
        return {k: (got.get(k), v) for k, v in want.items() if not same(got.get(k), v)}

    def call_trigger(self, service, timeout_s=15.0):
        """(success, message) of a std_srvs/Trigger service; (None, why) if it does not answer."""
        cli = self.node.create_client(Trigger, service)
        try:
            if not cli.wait_for_service(timeout_sec=timeout_s):
                return None, 'no such service'
            fut = cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout_s)
            return (fut.result().success, fut.result().message) if fut.done() else (None, 'no answer')
        finally:
            self.node.destroy_client(cli)

    def latched_string(self, topic, timeout_s=15.0):
        """The last message of a transient-local std_msgs/String topic, also if it was sent earlier."""
        got = []
        sub = self.node.create_subscription(String, topic, lambda m: got.append(m.data),
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + timeout_s
        while not got and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.node.destroy_subscription(sub)
        return got[-1] if got else None


def part_plain(b):
    """No arguments: everything runs, on sim time, with the values of landing.yaml."""
    check('landing.yaml: both nodes have a section', all(b.y.values()), str(sorted(b.conf)))
    check('landing.yaml: same sensor mount for the fake sensor and the controller',
          b.y[FAKE].get('mount_t_BS') == b.y[LANDING].get('mount_t_BS'),
          f"{b.y[FAKE].get('mount_t_BS')} vs {b.y[LANDING].get('mount_t_BS')}")
    run = b.run('ros2', 'launch', LAUNCH)
    for node in (FAKE, LANDING):
        wrong = b.differences(node, b.y[node])
        check(f'{node}: parameters as in landing.yaml', not wrong, f'(got, want): {wrong}')
    for node in (FAKE, LANDING, BRIDGE):
        check(f'{node}: use_sim_time', b.params(node, ['use_sim_time']).get('use_sim_time') is True)
    rc, log = run.stop()
    check('agent started as `MicroXRCEAgent udp4 -p 8888`', 'STAND-IN AGENT args: udp4 -p 8888\n' in log)
    check('no node died', 'has died' not in log.split('user interrupted')[0] and 'FATAL' not in log, '\n' + log)
    check('Ctrl-C stops everything cleanly', rc == 0 and 'escalating' not in log, f'exit {rc}\n{log[-1500:]}')


def part_arguments(b):
    """Typed arguments beat the params_file, and the params_file reaches both nodes."""
    b.conf[FAKE]['ros__parameters'].update(relocalize_s=4.5, pad_pose=[5.0, 5.0, 0.04, 0.0, 0.0, 0.0], seed=3)
    b.conf[LANDING]['ros__parameters'].update(kp=1.5)
    mine, csv = os.path.join(b.tmp, 'mine.yaml'), os.path.join(b.tmp, 'csv')
    with open(mine, 'w') as f:
        yaml.safe_dump(b.conf, f)
    run = b.run('ros2', 'launch', LAUNCH, f'params_file:={mine}', 'pad_pose:=1 2 0.04 0 0 0.5', 'pad_moving:=true',
                f'csv_dir:={csv}', 'fault_schedule:=3.0 1 0 1.0 2 0.5', 'seed:=7')
    wrong = b.differences(FAKE, {
        'relocalize_s': 4.5, 'pad_pose': [1.0, 2.0, 0.04, 0.0, 0.0, 0.5], 'pad_moving': True, 'csv_dir': csv,
        'fault_schedule': [3.0, 1.0, 0.0, 1.0, 2.0, 0.5], 'seed': 7})
    check('typed arguments and params_file at the fake sensor', not wrong, f'(got, want): {wrong}')
    wrong = b.differences(LANDING, {'kp': 1.5})
    check('params_file at the landing node', not wrong, f'(got, want): {wrong}')
    run.stop()


def part_bad_argument(b):
    """A mistake in the arguments stops the launch before anything runs (no orphan agent on port 8888)."""
    run = b.run('ros2', 'launch', LAUNCH, 'params_file:=/no/such/file.yaml')
    try:
        rc = run.p.wait(20)
    except subprocess.TimeoutExpired:
        rc = 'kept running'
    left = subprocess.run(['pgrep', '-a', '-g', str(run.p.pid)], capture_output=True, text=True).stdout
    _, log = run.stop()
    check('a missing params_file is refused', rc == 1 and 'params_file not found' in log, f'exit {rc}\n{log}')
    check('nothing is left running after that', not left and 'STAND-IN AGENT' not in log, f'left: {left}\n{log}')


def part_defaults(b):
    """landing.yaml repeats the fake sensor's built-in defaults, which FIDELITY.md validated."""
    prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'kipa_sim'], capture_output=True, text=True, check=True).stdout
    run = b.run(os.path.join(prefix.strip(), 'lib', 'kipa_sim', 'fake_kipa_node'))
    wrong = b.differences(FAKE, b.y[FAKE])
    # The pad's default height is written down in three places.
    with open(os.path.join(prefix.strip(), 'share', 'kipa_sim', 'scripts', 'start_world.sh')) as f:
        pad = [float(v) for v in re.search(r'PAD_POSE="\$\{ARGS\[1\]:-([^}]*)\}"', f.read()).group(1).split()]
    diff = b.differences(FAKE, {'pad_pose': pad})
    check('default pad_pose == default PAD_POSE of start_world.sh', not diff, f'(got, want): {diff}')
    below = b.y[LANDING].get('pad_below_home_m')
    check('landing.yaml pad_below_home_m == x500 body height at rest (0.227 m) - pad height', same(below, 0.227 - pad[2]),
          f'got {below}, want {0.227 - pad[2]:.3f}')
    run.stop()
    check('landing.yaml fake_kipa_node == defaults in sensor_model.hpp (change both together, then redo FIDELITY.md)',
          bool(b.y[FAKE]) and not wrong, f'(default, landing.yaml): {wrong}')


def part_approach(b):
    """The start service answers, and says why it refuses. No PX4 here, so nothing may start."""
    run = b.run('ros2', 'launch', LAUNCH)
    before = b.latched_string('/landing/approach_state')
    check('approach_state is OFF from the start', before == 'OFF', repr(before))
    ok, message = b.call_trigger('/landing/start_approach')
    check('start_approach is refused without PX4', ok is False and 'not armed' in message, repr((ok, message)))
    state = b.latched_string('/landing/approach_state')
    check('the refusal is on /landing/approach_state', state == 'OFF: refused: the drone is not armed', repr(state))
    run.stop()


PARTS = {'plain': part_plain, 'arguments': part_arguments, 'bad_argument': part_bad_argument,
         'defaults': part_defaults, 'approach': part_approach}

if len(sys.argv) > 2:
    with tempfile.TemporaryDirectory() as tmp_dir:
        bench = Bench(tmp_dir, sys.argv[2])
        PARTS[sys.argv[2]](bench)
        rclpy.shutdown()
    print('\n'.join(f'FAIL {sys.argv[2]}: {x}' for x in fails), end='\n' if fails else '')
    sys.exit(1 if fails else 0)
procs = [subprocess.Popen([sys.executable, __file__, PKG, part]) for part in PARTS]
bad = sum(p.wait() != 0 for p in procs)
print(f'{bad} of {len(PARTS)} parts failed' if bad else f'sim.launch.py + landing.yaml: OK ({len(PARTS)} parts)')
sys.exit(1 if bad else 0)
