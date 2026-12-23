# Landing scenario results

The pass tables of the simulation scenarios (plan Task 12), newest first. Everything else in this folder stays on the
computer that flew it: git ignores it. How to fly the scenarios:
[`ros2_ws/README.md`](../ros2_ws/README.md#automatic-landing-scenarios).

## 2026-12-23, commit `4de68ae`, branch `sima`: with the GPS approach

37 of 37 flights passed, and no flight had to be repeated. No drone crashed. The GPS scenarios (S7) were flown 5 times each,
the older ones 2 times each, to see whether the new code broke the landing.

> **Not enough for the first real flight.** `process.md` §10 asks for 10 runs each of S1–S5c on the final code. These are
> still to be flown. S7 needs 5, by decision of 2026-12-23.

| Scenario | Result | Pass rule | Outcome | Touchdown error, mean / max |
|---|---|---|---|---|
| S7a GPS approach from 60 m, four sides | **PASS** 5/5 | On the pad, error < 10 cm | 5 on the pad | 1.7 / 3.0 cm |
| S7b the pad's coordinates 5 m wrong | **PASS** 5/5 | On the pad, error < 10 cm | 5 on the pad | 2.0 / 4.4 cm |
| S7c the pad's coordinates 30 m wrong | **PASS** 5/5 | Gives up, ends in Hold, never below 8.5 m | 5 gave up, lowest 9.27 m | – |
| S7d Return selected on the way | **PASS** 5/5 | PX4 stays in Return, no command from our node | 5 in Return, 0 commands | – |
| S7e landing node killed on the way | **PASS** 5/5 | PX4 hovers less than 2 m from the pad's centre, never below 8.5 m | At most 0.05 m away, lowest 9.38 m | – |
| S1 normal landing, two of the four headings | **PASS** 2/2 | On the pad, error < 10 cm | 2 on the pad | 3.1 / 3.4 cm |
| S2 far start | **PASS** 2/2 | On the pad | 2 on the pad | 2.5 / 2.8 cm |
| S3 sensor faults at 3.0, 1.0 and 0.4 m | **PASS** 2/2 | As on 2026-12-22 | 2 on the pad | 3.2 / 3.3 cm |
| S4 gust of 8 N in TRACK and COMMIT | **PASS** 2/2 | On the pad | 2 on the pad | 2.9 / 3.3 cm |
| S5 landing node killed | **PASS** 2/2 | PX4 in Hold within 1 s, no crash | Hold after 0.56 and 0.60 s | – |
| S5c no 6DOF | **PASS** 2/2 | Gives up, never below 4.7 m | 2 gave up, lowest 4.98 m | – |
| S5b RC loss, stick override | **not done** | By hand, with QGroundControl | – | – |
| GPS approach: geofence, Pause button, take-over with the sticks | **not done** | By hand, with QGroundControl | – | – |

No flight of the older scenarios was worse than the worst one of 2026-12-22 (below).

**Pause and failsafe during an approach** were flown separately, because S7 cannot show them: PX4 stays in Hold in both cases.
All four checks passed (`tools/sitl_headless/check_approach_override.py`, one flight on the same commit):

- **Pause right after the start, and again 0.8 m before the pad:** the node noticed it within 0.5 s and sent nothing more. The
  first time, the drone still flew about 4 m further. A script sent the command that QGC's Pause sends.
- **Failsafe on the way:** PX4 holds for 5 s and then returns. The node sent nothing in that time, and refused a new start.
- **A new start afterwards** worked.

### What these results do not show

- **S7 has only 5 runs per scenario, and S1–S5c only 2.** Something that goes wrong in 1 of 10 flights can easily go unseen.
- **Simulated GPS is better than real GPS.** It is right to within a few centimetres (S7e hovered at most 5 cm from the true
  centre) and never jumps. The errors in S7b and S7c are in the pad's coordinates, and stay the same during the flight.
- **The 17 m outdoor range of the homing beacon (1668) is an estimate.** If it is below about 12 m, `approach_height_m` must
  come down (design, section 5).
- **Nobody has flown the take-over with sticks, pressed Pause in QGC, or used QGC's geofence.** S7d selects Return with a
  command. A target outside a geofence was flown only once, with a PX4 parameter and without our node: PX4 stayed where it was.
  How our node reacts to that has only been tested in unit tests.
- **The failsafe was a lost ground station, not a lost RC.** The simulation has no RC. PX4 waits the same
  5 s in both cases, but only the first one was flown.
- **No approach was longer than 90 m, and there was no wind.** 60 m took 25–40 s, because PX4 often flew slower than the allowed
  3 m/s. The limit is 90 s. The longest time without coming 1 m closer was 1.7 s; the limit is 5 s.
- **Every approach started at the right height.** The scenarios wait until PX4's height is right to within 0.3 m, because in the
  simulation it can still be 2 m wrong after the take-off.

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
