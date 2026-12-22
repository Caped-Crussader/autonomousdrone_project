#!/usr/bin/env python3
"""check_ekf_gaps.py LOG.ulg [...] — was the computer fast enough for this SITL flight?

When the CPU is overloaded, PX4's estimator (EKF2) misses IMU samples. Its velocity then drifts
from the truth (by 0.65 m/s in one landing), and the flight looks like a controller bug. A
healthy flight has no gap: the estimator then runs every 8-20 ms. Exit code 1 if any log has one.

Run in the px4 distrobox (needs pyulog). Logs: sim_runs/px4/<date>/log/*/*.ulg
"""
import sys

import numpy as np
from pyulog import ULog

MAX_GAP_S = 0.030
CYCLES = 'estimator_aid_src_ev_hgt'  # logged on every estimator cycle in SITL (100 Hz)
bad = False
for path in sys.argv[1:] or sys.exit(__doc__):
    data = {d.name: d.data for d in ULog(path, [CYCLES, 'vehicle_status']).data_list}
    armed = data['vehicle_status']['timestamp'][data['vehicle_status']['arming_state'] == 2] * 1e-6
    if not len(armed):
        print(f'{path}: never armed')
        continue
    t = data[CYCLES]['timestamp'] * 1e-6
    t = t[(t > armed[0]) & (t < armed[-1])]
    dt = np.diff(t)
    gaps = np.flatnonzero(dt > MAX_GAP_S)
    bad |= bool(len(gaps))
    where = ', '.join(f'{dt[i] * 1e3:.0f} ms at {t[i]:.1f} s' for i in gaps[:5]) + (' ...' if len(gaps) > 5 else '')
    print(f'{path}: {f"OVERLOADED, {len(gaps)} gaps: {where}" if len(gaps) else "OK"} '
          f'(armed {armed[-1] - armed[0]:.0f} s, longest cycle {dt.max() * 1e3:.0f} ms)')
sys.exit(bad)
