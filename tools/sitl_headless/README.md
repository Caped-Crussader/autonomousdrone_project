# sitl_headless — scripted SITL sessions without QGC

These are the reference tools Claude used on branch `sima` (plan Tasks 9–10). They exist
because a headless session cannot click in QGC or type at `pxh>`. They are **not** the
pipeline: plan Task 11 (`start_px4.sh`, `sim.launch.py`) and Task 12 (`run_scenario.py`)
build the real one-command launch and scenario runner.

| File | What it does |
|---|---|
| `session.sh` | Starts the world, PX4, the XRCE agent, `fake_kipa.launch.py` and a bag recording, then runs a pilot. On exit it stops everything, by process group. |
| `check_step2.py` | Runs the plan Task 9 Step 2 checks (rate, height, signs, altitude sweep) on a `session.sh` run of `fly_pattern.py --pattern step2`. |

Run both inside the `px4` distrobox, after building `ros2_ws`:

```bash
# Task 9 Step 2: hover over the pad, 1 m north, 1 m east, altitude sweep to 7 m
distrobox enter px4 -- env HZ_AFTER=hover_1m tools/sitl_headless/session.sh step2 \
    "0 0 0.06 0 0 0" "0 0 0.04 0 0 0" -- --pattern step2
distrobox enter px4 -- bash -c 'source ros2_ws/env.sh && python3 tools/sitl_headless/check_step2.py sim_runs/headless/step2'

# Task 9 Step 4: fidelity flight with CSV export, then the real-log analysis on the CSVs
distrobox enter px4 -- tools/sitl_headless/session.sh fidelity "0 0 0.06 0 0 0" "0 0 0.04 0 0 0" \
    csv_dir:=$PWD/sim_runs/headless/fidelity/fake_csv -- --pattern fidelity
CSV_ONLY=1 OUT=sim_runs/headless/fidelity/an tools/falcon_log_analysis/run_all.sh none sim_runs/headless/fidelity/fake_csv
```

The arguments are: run name, `DRONE_POSE` and `PAD_POSE` (both as for `start_world.sh`), then
`fake_kipa.launch.py` arguments, then `--` and the `fly_pattern.py` arguments. The pilot can be
replaced, and the session tuned, through environment variables:

| Variable | Effect |
|---|---|
| `PILOT_CMD` | A shell command run in the foreground instead of `fly_pattern.py`. |
| `EXTRA_CMD` | A background command, for example a node under test. |
| `HOLD_S` | With no pilot at all, how many seconds to wait. |
| `BAG_TOPICS` | The topics to record. |
| `PX4_EXTRA_ENV` | More `PX4_PARAM_*` assignments for PX4. |
| `PX4_SHOW_PARAMS` | More params to print into `params.log`. |

Things it does that are easy to get wrong by hand:

- **PX4 gets a private working directory:** `px4 -d -w sim_runs/headless/<name>/px4`.
  Runtime `param set` is autosaved into PX4's `parameters.bson`. With the default rootfs that
  file lives in `~/Code/PX4-Autopilot/build/...` and would change your later runs. Here it stays
  in the run directory, and the PX4 tree is never written.
- **`NAV_DLL_ACT 0` is set after boot**, with `px4-param`, because the environment variable
  cannot set a firmware default.
- **SIGINT is restored for background jobs** (`env --default-signal=INT`). A non-interactive
  shell starts background jobs with SIGINT ignored. Without the restore, `ros2 bag` is killed
  and leaves a bag with no `metadata.yaml`, which `ros2 bag reindex` can repair.
- **The output folder is `sim_runs/headless/<name>/`**, which git ignores. It holds `*.log`,
  `params.log`, `gz_topics.txt`, `bag/` and `px4/`.
