#!/usr/bin/env python3
"""check_landing.py RUN_DIR [PAD_X PAD_Y [PAD_Z]] — plan Task 10 Step 3 checks from a session.sh run of
landing_offboard_node + pilot_offboard_landing.sh: /landing/state timeline (sim time), PX4
nav_state changes, touchdown point vs the pad centre (ground truth), and the estimate's error.

Truth: /sim/truth/drone_odom = x500 model frame (absolute world pose, ENU); base_link = +0.24 m
up; the sensor is 0.127 m below base_link. PAD_Z = pad top above the ground, default 0.15 m; for
recordings made before the pad got its wheels (up to run t11_final) give 0 0 0.04. /landing/pad_rel = pad centre minus body, NED.
"""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

run = sys.argv[1]
pad = np.array([float(sys.argv[2]), float(sys.argv[3])]) if len(sys.argv) > 3 else np.zeros(2)
PAD_Z = float(sys.argv[4]) if len(sys.argv) > 4 else 0.15
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=f'{run}/bag', storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
ty = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
odom, rel, states, nav, land = [], [], [], [], []
last_rx = 0.0
clock_map = []  # (rx wall, sim) from odom, to place untimed messages on the sim clock
while r.has_next():
    tp, d, trx = r.read_next()
    m = deserialize_message(d, ty[tp])
    rx = trx * 1e-9
    if tp == '/sim/truth/drone_odom':
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        odom.append((t, p.x, p.y, p.z))
        clock_map.append((rx, t))
    elif tp == '/landing/pad_rel':
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        rel.append((t, m.vector.x, m.vector.y, m.vector.z))
    elif tp == '/landing/state':
        states.append((rx, m.data))
    elif tp == '/fmu/out/vehicle_status_v1':
        if not nav or nav[-1][1] != m.nav_state or nav[-1][2] != m.arming_state:
            nav.append((rx, m.nav_state, m.arming_state))
    elif tp == '/fmu/out/vehicle_land_detected':
        if not land or land[-1][1] != m.landed:
            land.append((rx, m.landed))
odom = np.array(odom); rel = np.array(rel); cm = np.array(clock_map)
sim = lambda rx: float(np.interp(rx, cm[:, 0], cm[:, 1]))
truth = lambda t: np.array([np.interp(t, odom[:, 0], odom[:, k]) for k in (1, 2, 3)])
print('state timeline (sim time, truth sensor height above pad top, horizontal distance to pad):')
for rx, s in states:
    t = sim(rx); p = truth(t)
    print(f'  {t:8.2f}  {s:10s}  h_sensor {p[2] + 0.24 - 0.127 - PAD_Z:6.2f} m  xy-dist {np.hypot(*(p[:2] - pad)):5.2f} m')
print('PX4 nav_state/arming changes:', [(round(sim(rx), 2), n, a) for rx, n, a in nav])
print('land_detected changes:', [(round(sim(rx), 2), l) for rx, l in land])
t_land = next((sim(rx) for rx, l in land[1:] if l), None)
if t_land is not None:
    p = truth(t_land)
    err = np.hypot(*(p[:2] - pad))
    print(f'touchdown (first landed=True at {t_land:.2f}): base_link at ({p[0]:.3f}, {p[1]:.3f}), '
          f'horizontal error to pad centre {err * 100:.1f} cm -> {"ON PAD" if err < 0.40 else "OFF PAD"} (< 40 cm), '
          f'{"< 10 cm (S1 criterion)" if err < 0.10 else ">= 10 cm"}')
for (_, _, a0), (rx, _, a1) in list(zip(nav, nav[1:]))[1:]:  # arming again after the first flight
    if a0 != 2 and a1 == 2 and t_land is not None and sim(rx) > t_land:
        t = sim(rx)
        q = np.array([truth(x) for x in np.arange(t, t + 6.0, 0.1)]) - truth(t)
        print(f'armed again at {t:.2f}, at ({truth(t)[0]:.2f}, {truth(t)[1]:.2f}): in the next 6 s it moved '
              f'{np.hypot(q[:, 0], q[:, 1]).max():.2f} m horizontally and climbed {q[:, 2].max():.2f} m')
p_end = odom[-1]
print(f'end of run: base_link ({p_end[1]:.3f}, {p_end[2]:.3f}, {p_end[3] + 0.24:.3f}) m')
# estimate error: /landing/pad_rel (NED) vs truth pad - body (NED: N = y, E = x, D = -z)
ok = np.isfinite(rel[:, 1])
err = []
for t, n, e, dn in rel[ok]:
    p = truth(t)
    tn, te, td = pad[1] - p[1], pad[0] - p[0], (p[2] + 0.24) - PAD_Z
    err.append((t, n - tn, e - te, dn - td, td))
err = np.array(err)
for lo, hi in ((5.5, 20), (1.0, 5.5), (0.3, 1.0)):
    m = (err[:, 4] - 0.127 >= lo) & (err[:, 4] - 0.127 < hi)
    if m.any():
        print(f'estimate error, sensor height {lo}-{hi} m: horizontal median {np.median(np.hypot(err[m, 1], err[m, 2])) * 100:.1f} cm, '
              f'p95 {np.percentile(np.hypot(err[m, 1], err[m, 2]), 95) * 100:.1f} cm; vertical median {np.median(err[m, 3]) * 100:+.1f} cm  (n={m.sum()})')
