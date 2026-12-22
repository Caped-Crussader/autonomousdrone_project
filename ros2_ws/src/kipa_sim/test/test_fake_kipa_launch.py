#!/usr/bin/env python3
"""fake_kipa.launch.py: which parameter values reach fake_kipa_node (no ROS graph needed).

A params_file (e.g. landing.yaml) must win over the launch file's own defaults, and an
argument the user types must win over the params_file. Usage: test_fake_kipa_launch.py PKG_DIR
"""
import importlib.util
import os
import sys
import tempfile

import yaml
from launch import LaunchContext

sys.dont_write_bytecode = True  # importing the launch file must not leave __pycache__ in the source tree
PKG = sys.argv[1]
spec = importlib.util.spec_from_file_location('fake_kipa_launch', os.path.join(PKG, 'launch', 'fake_kipa.launch.py'))
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
mod.get_package_share_directory = lambda pkg: PKG  # the source tree has the same config/ layout


def effective(**typed):
    """Parameter values fake_kipa_node ends up with: later entries win, as in ROS 2 launch."""
    ctx = LaunchContext()
    for a in mod.generate_launch_description().entities:
        if hasattr(a, 'default_value') and a.default_value:
            ctx.launch_configurations[a.name] = ''.join(s.text for s in a.default_value)
        elif hasattr(a, 'default_value'):
            ctx.launch_configurations[a.name] = ''
    ctx.launch_configurations.update(typed)
    nodes = {}
    mod.Node = lambda **kw: nodes.setdefault(kw['executable'], kw)
    mod._setup(ctx)
    out = {}
    for p in nodes['fake_kipa_node']['parameters']:
        out.update(p if isinstance(p, dict) else yaml.safe_load(open(p))['fake_kipa_node']['ros__parameters'])
    return out


fails = []


def check(name, got, want):
    if got != want:
        fails.append(f'{name}: got {got!r}, want {want!r}')


with tempfile.TemporaryDirectory() as d:
    f = os.path.join(d, 'landing.yaml')
    with open(f, 'w') as fh:
        yaml.safe_dump({'fake_kipa_node': {'ros__parameters': {
            'seed': 7, 'pad_pose': [1.0, 2.0, 0.04, 0.0, 0.0, 0.0], 'pad_moving': True, 'csv_dir': '/from/yaml',
            'fault_schedule': [3.0, 1.0, 0.0], 'beacons_file': '/from/yaml/beacons.yaml'}}}, fh)
    e = effective(params_file=f)
    check('seed from params_file', e.get('seed'), 7)
    check('pad_pose from params_file', e.get('pad_pose'), [1.0, 2.0, 0.04, 0.0, 0.0, 0.0])
    check('pad_moving from params_file', e.get('pad_moving'), True)
    check('csv_dir from params_file', e.get('csv_dir'), '/from/yaml')
    check('fault_schedule from params_file', e.get('fault_schedule'), [3.0, 1.0, 0.0])
    check('beacons_file from params_file', e.get('beacons_file'), '/from/yaml/beacons.yaml')
    e = effective(params_file=f, seed='3', pad_pose='0 0 0.04 0 0 0', pad_moving='false', csv_dir='/typed')
    check('typed seed wins', e.get('seed'), 3)
    check('typed pad_pose wins', e.get('pad_pose'), [0.0, 0.0, 0.04, 0.0, 0.0, 0.0])
    check('typed pad_moving wins', e.get('pad_moving'), False)
    check('typed csv_dir wins', e.get('csv_dir'), '/typed')

e = effective()
check('use_sim_time', e.get('use_sim_time'), True)
check('installed beacon map by default', e.get('beacons_file'), os.path.join(PKG, 'config', 'beacons.yaml'))
try:
    effective(pad_pose='0 0 0.04')
    fails.append('a pad_pose with 3 numbers must be refused')
except RuntimeError:
    pass

print('\n'.join('FAIL ' + x for x in fails) if fails else 'fake_kipa.launch.py: OK')
sys.exit(1 if fails else 0)
