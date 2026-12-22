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
    """Parameter values fake_kipa_node ends up with, by the rule ROS 2 really applies.

    All sources are merged into one table with one entry per node key ('/**', 'fake_kipa_node',
    ...), kept in order of FIRST appearance; the matching entries are then applied in that
    order. So a later '/**' value does not beat an earlier 'fake_kipa_node' one. (Measured with
    the node itself; landing_bringup/test/test_sim_launch.py checks it end to end.)
    """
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
    table = {}
    for p in nodes['fake_kipa_node']['parameters']:
        # launch_ros writes a dict under '/**'
        for key, section in ({'/**': {'ros__parameters': p}} if isinstance(p, dict) else yaml.safe_load(open(p))).items():
            table.setdefault(key, {}).update(section['ros__parameters'])
    out = {}
    for key, values in table.items():
        if key in ('/**', 'fake_kipa_node', '/fake_kipa_node'):
            out.update(values)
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
    e = effective(params_file=f, seed='3', pad_pose='0 0 0.04 0 0 0', pad_moving='false', csv_dir='/typed',
                  fault_schedule='1.0 2 0.5')
    check('typed seed wins', e.get('seed'), 3)
    check('typed pad_pose wins', e.get('pad_pose'), [0.0, 0.0, 0.04, 0.0, 0.0, 0.0])
    check('typed pad_moving wins', e.get('pad_moving'), False)
    check('typed csv_dir wins', e.get('csv_dir'), '/typed')
    check('typed fault_schedule wins', e.get('fault_schedule'), [1.0, 2.0, 0.5])
    check('params_file still used for the rest', e.get('beacons_file'), '/from/yaml/beacons.yaml')

e = effective()
check('use_sim_time', e.get('use_sim_time'), True)
check('installed beacon map by default', e.get('beacons_file'), os.path.join(PKG, 'config', 'beacons.yaml'))
try:
    effective(pad_pose='0 0 0.04')
    fails.append('a pad_pose with 3 numbers must be refused')
except RuntimeError:
    pass

try:
    effective(params_file='/no/such/file.yaml')
    fails.append('a params_file that does not exist must be refused (ROS only warns and uses the defaults)')
except RuntimeError:
    pass
except OSError:  # effective() itself could not read it: the launch file let it through
    fails.append('a params_file that does not exist must be refused (ROS only warns and uses the defaults)')

print('\n'.join('FAIL ' + x for x in fails) if fails else 'fake_kipa.launch.py: OK')
sys.exit(1 if fails else 0)
