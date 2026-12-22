# Landing scenario results

The pass table of the simulation scenarios (plan Task 12). Everything else in this folder stays on the
computer that flew it: git ignores it. How to fly the scenarios:
[`ros2_ws/README.md`](../ros2_ws/README.md#automatic-landing-scenarios).

## 2026-12-22, commit `9f55895`, branch `sima`

20 flights per scenario, one at a time, in real time. 120 of 120 passed, and no flight had to be repeated.

| Scenario | Result | Pass rule | Outcome | Touchdown error, mean / max |
|---|---|---|---|---|
| S1 normal landing, four headings | **PASS** 20/20 | On the pad, error < 10 cm | 20 on the pad | 1.7 / 4.9 cm |
| S2 far start | **PASS** 20/20 | On the pad | 20 on the pad | 2.3 / 5.4 cm |
| S3 sensor faults at 3.0, 1.0 and 0.4 m | **PASS** 20/20 | See below; on the pad, or gives up | 20 on the pad | 4.0 / 10.0 cm |
| S4 gust of 8 N in TRACK and COMMIT | **PASS** 20/20 | On the pad | 20 on the pad | 2.5 / 4.6 cm |
| S5 landing node killed | **PASS** 20/20 | PX4 in Hold within 1 s, no crash | Hold after 0.52–0.72 s | – |
| S5c no 6DOF | **PASS** 20/20 | Gives up, never below 4.7 m | 20 gave up, lowest 4.84 m | – |
| S5b RC loss, stick override | **not done** | By hand, with QGroundControl | – | – |

"On the pad" means less than 18 cm from the centre. No drone crashed in any of these flights.

S3 in detail (worst of 10 faults per row):

| Fault | Descent command stopped after | Limit | Height lost | Limit |
|---|---|---|---|---|
| DROPOUT at 3.0 m | 72 ms | 100 ms | 16.0 cm | 30 cm |
| DEGRADE at 3.0 m | 128 ms | 250 ms | 20.2 cm | 30 cm |
| DROPOUT at 1.0 m | 72 ms | 100 ms | 7.0 cm | 15 cm |
| DEGRADE at 1.0 m | 152 ms | 250 ms | 9.4 cm | 15 cm |
| DROPOUT at 0.4 m | 72 ms | 100 ms | 2.2 cm | 5 cm |
| DEGRADE at 0.4 m | 132 ms | 250 ms | 4.5 cm | 5 cm |

### What these results do not show

- **S4 passes only with a rule the team has not signed off yet.** With process.md's "no abort in COMMIT",
  the drone was blown off the pad and crashed. `commit_abort_exy_m` in `landing.yaml` lets it climb and try
  again. The S3 limits and the 18 cm rule are waiting for sign-off, too.
- **A gust just before or after touch-down still crashes the drone.** S4's gust comes at the start of
  COMMIT. The same gust 0.6 s later, or on the pad with the motors still running, blew it off the pad (one
  flight each).
- **S2 started a little inside the edge.** PX4's height estimate is still settling during the climb, so the
  true sensor height at the start was 9.7–11.5 m, not always the full 12 m. S1: 7.8–9.4 m instead of 10 m.
- **S5 never hit the last 25 cm in the air.** 19 kills came in HOMING or TRACK, one on the pad.
- **It is a simulation.** Sensor ranges and noise come from the indoor log. Repeat this after the outdoor
  measurements (process.md §9).
