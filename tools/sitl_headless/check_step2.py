#!/usr/bin/env python3
"""check_step2.py RUN_DIR [PAD_Z] — plan Task 9 Step 2 open-loop checks from a session.sh run
(fly_pattern.py --pattern step2): reads RUN_DIR/bag and RUN_DIR/segments.csv.

Truth: /sim/truth/drone_odom is the x500 MODEL frame's world pose; base_link = +0.24 m (level),
sensor = base_link - 0.127 m, pad top = PAD_Z (default 0.15 m; 0.04 for recordings made before the
pad got its wheels) -> sensor height above pad = odom z + 0.113 - PAD_Z.
"""
import bisect
import csv
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

run = sys.argv[1]
PAD_Z = float(sys.argv[2]) if len(sys.argv) > 2 else 0.15
H_ODOM = 0.24 - 0.127 - PAD_Z  # sensor height above the pad minus odom z
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=f'{run}/bag', storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
cls = {n: get_message(t) for n, t in types.items()}

def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9

pose, odom, ang, status, fault = [], [], [], [], []
while reader.has_next():
    topic, data, t_rx = reader.read_next()
    m = deserialize_message(data, cls[topic])
    if topic == '/falcon/pose6dof':
        pose.append((st(m.header), t_rx * 1e-9, m.seq, m.x, m.y, m.z, float(np.sqrt(max(m.var_x, m.var_y, m.var_z)))))
    elif topic == '/sim/truth/drone_odom':
        p = m.pose.pose.position
        odom.append((st(m.header), p.x, p.y, p.z))
    elif topic == '/falcon/relative_angles':
        ang.append((st(m.header), [a.id for a in m.angles]))
    elif topic == '/falcon/status':
        status.append((st(m.header), m.severity, m.event_code, m.message))
    elif topic == '/kipa_sim/fault_active':
        fault.append((t_rx * 1e-9, bool(m.data)))
pose = np.array(pose)
odom = np.array(odom)
segs = {r['segment']: (float(r['t_start']), float(r['t_end'])) for r in csv.DictReader(open(f'{run}/segments.csv'))}
L = 1.0 / 380.0

def truth_at(t):  # interpolated odom (x, y, z) at sim time t
    return np.array([np.interp(t, odom[:, 0], odom[:, k]) for k in (1, 2, 3)])

def in_seg(name, settle=3.0):
    a, b = segs[name]
    return (pose[:, 0] >= a + settle) & (pose[:, 0] <= b)

print(f'poses {len(pose)}, odom {len(odom)}, angle frames {len(ang)}, status msgs {len(status)}')
for s in status:
    print(f'  status t={s[0]:.3f} sev={s[1]} code={s[2]} "{s[3]}"')

# --- A: hover ~1 m over the pad
m = in_seg('hover_1m')
P = pose[m]
a, b = P[0, 0], P[-1, 0]
gaps = np.diff(P[:, 0])
frames = P[-1, 2] - P[0, 2] + 1
wall = P[-1, 1] - P[0, 1]
print('\nA. hover over the pad (segment hover_1m, after 3 s settle)')
print(f'   sim span {b - a:.2f} s: {len(P)} poses, frame seq span {frames:.0f} -> {frames / (b - a):.1f} frames/s (sim), '
      f'{len(P) / (b - a):.1f} poses/s (sim); wall {wall:.2f} s -> {len(P) / wall:.1f} poses/s; RTF {(b - a) / wall:.3f}')
print(f'   largest gap between poses {gaps.max() * 1e3:.1f} ms; gaps > 0.1 s: {int((gaps > 0.1).sum())}')
T = np.array([truth_at(t - L) for t in P[:, 0]])
z_base = T[:, 2] + 0.24
expect_y = -(z_base - 0.127 - PAD_Z)
err = P[:, 4] - expect_y
print(f'   sensor height (truth) median {np.median(-expect_y):.3f} m')
print(f'   y - (-(z_base - 0.127 - PAD_Z)): median {np.median(err) * 100:+.2f} cm, |max| {np.abs(err).max() * 100:.2f} cm '
      f'-> {"PASS" if np.abs(err).max() < 0.05 else "FAIL"} (< 5 cm)')
print(f'   reported worst-axis sigma median {np.median(P[:, 6]) * 100:.2f} cm')
# healthy = received while /kipa_sim/fault_active was false (evaluator-only topic; wall rx times)
ft = np.array([f[0] for f in fault]); fv = np.array([f[1] for f in fault])
active = np.array([fv[np.searchsorted(ft, rx, side='right') - 1] if np.searchsorted(ft, rx, side='right') > 0 else False
                   for rx in P[:, 1]])
h = ~active
print(f'   excluding fault episodes ({int(active.sum())} poses while fault_active): |max| {np.abs(err[h]).max() * 100:.2f} cm '
      f'-> {"PASS" if np.abs(err[h]).max() < 0.05 else "FAIL"} (< 5 cm); during faults |max| '
      f'{(np.abs(err[active]).max() * 100 if active.any() else 0):.2f} cm, sigma median '
      f'{(np.median(P[active, 6]) * 100 if active.any() else 0):.1f} cm')

# --- B/C: sign checks
for name, col, truthcol, label in (('north_1m', 5, 1, 'z (north)'), ('east_1m', 3, 0, 'x (east)')):
    m = in_seg(name)
    P = pose[m]
    T = np.array([truth_at(t - L) for t in P[:, 0]])
    print(f'\n{"B" if name.startswith("north") else "C"}. {name}: pose {label} median {np.median(P[:, col]):+.3f} m '
          f'(truth drone {"N" if truthcol == 1 else "E"} offset from pad {np.median(T[:, truthcol]):+.3f} m); '
          f'other horizontal axis median {np.median(P[:, 3 if col == 5 else 5]):+.3f} m')

# --- D: altitude sweep
a, b = segs['sweep_up']
m = (pose[:, 0] >= a) & (pose[:, 0] <= b)
P = pose[m]
h_pose = np.array([truth_at(t - L)[2] + H_ODOM for t in P[:, 0]])
print('\nD. altitude sweep (segment sweep_up)')
print(f'   highest sensor height (truth) with a pose: {h_pose.max():.3f} m (expect ~5.7-5.8 m: small-LED range '
      f'8.0 x 0.72 = 5.76 m)')
hs1668 = [truth_at(t - 1.0 / 380.0)[2] + H_ODOM for t, ids in ang if a <= t <= b and 1668 in ids]
hs_any = [truth_at(t - 1.0 / 380.0)[2] + H_ODOM for t, ids in ang if a <= t <= b]
print(f'   frames with 1668 during the sweep: {len(hs1668)}, highest sensor height with 1668: {max(hs1668):.3f} m; '
      f'frames above 6.0 m: {sum(h > 6.0 for h in hs_any)}, of which with 1668: {sum(h > 6.0 for h in hs1668)}')
top = [ids for t, ids in ang if a <= t <= b and truth_at(t - L)[2] + H_ODOM > 6.5]
if top:
    print(f'   ids seen above 6.5 m: {sorted(set(i for ids in top for i in ids))}')
