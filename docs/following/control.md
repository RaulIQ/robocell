# RGB frame to velocity command

Use `--profile` with the following validator to time the control loop and record CPU usage. It enables diagnostic topics for that launch. Run the two scenarios sequentially in a Linux development container with cgroup v2, Cyclone DDS and a sourced workspace. Use a fresh output directory for each run.

```bash
python -m docs.following.validate --scenario frame_pacing --seed 198 \
  --profile --interactive-rgbd --visual-fusion --output log/moving
python -m docs.following.validate --scenario loss_recovery --seed 174 \
  --profile --interactive-rgbd --visual-fusion --slam --output log/loss
```

The first run holds the cube at stand-off, moves it from seconds 8 to 16 and lets the robot settle. The second run drives an obstacle across the line of sight. Both use a fresh RTAB-Map database, the 68 ms camera period, full-resolution RGB-D, depth SLAM and visual fusion with the viewer and RViz closed.

## Baseline for #207

These are individual runs on top of `d88c40f` with the profiling changes, ROS 2 Jazzy, Cyclone DDS, EGL and an Intel Core i5-12400 with 12 logical CPUs. Other simulations shared the host. The scenarios ran sequentially for 26 and 30 simulated seconds. Both maintained a real-time factor of 1.00.

| Wall time in ms, median / p95 | Moving cube | Occlusion |
| --- | ---: | ---: |
| RGB publication to ArUco callback | 20.1 / 38.5 | 19.6 / 44.1 |
| Callback to camera detection | 67.0 / 83.3 | 83.2 / 119.2 |
| Camera detection to target pose | 7.4 / 12.7 | 4.5 / 18.6 |
| RGB publication to target pose | 96.9 / 120.9 | 112.1 / 155.0 |
| Target pose to TargetCritic scoring | 50.9 / 166.3 | 153.2 / 285.2 |
| Scoring to navigation velocity | 2.5 / 6.4 | 2.5 / 6.2 |
| Navigation velocity to mux output | 0.16 / 1.31 | 0.25 / 1.28 |
| **RGB publication to mux output** | **149.2 / 267.5** | **295.6 / 397.7** |

| Sample coverage and tracking | Moving cube | Occlusion |
| --- | ---: | ---: |
| RGB deliveries matching calibration stamps | 320/353 | 277/332 |
| Valid detections per calibration stamp | 73.7% | 31.3% |
| Target poses matched to RGB | 260 | 104 |
| Commands matched to RGB | 118/126 (93.7%) | 18/254 (7.1%) |
| Distinct RGB frames used by those commands | 78 | 6 |
| Absolute horizontal error, p95 | 1.30° | 20.80° |
| Longest reported loss to detection | 166 ms | 5,929 ms |
| Completed reacquisitions / outages | 3/3 | 9/9 |

During the moving run, 18 of 118 matched commands used a pose published more than 100 ms before scoring. The long delay before scoring includes reuse of an older observation. The scoring-to-navigation interval starts inside MPPI and covers only the remaining work. During occlusion, just six frames contributed to the command sample. Its latency percentiles describe that small subset and cannot characterize search or stop commands.

| CPU usage in logical cores | Moving cube | Occlusion |
| --- | ---: | ---: |
| Host total | 9.53 | 10.15 |
| Scenario container | 4.99 | 4.50 |
| Simulator | 0.91 | 0.83 |
| ArUco | 0.84 | 0.62 |
| Composed RTAB-Map | 0.63 | 0.53 |
| Validator including profiling | 0.60 | 0.51 |
| Depth registration | 0.36 | 0.31 |
| Controller server | 0.10 | 0.09 |

The moving run passed with 0.80 m of resumed travel, a median following distance of 1.16 m and no contacts. Two earlier trials during probe development failed with 0.25 m and 0.38 m of travel against a 0.50 m minimum. Host usage reached 10.86 cores in the latter trial. Repeat on an idle host before attributing changes to an optimization.

The occlusion run failed with two contact reports. The robot stopped in 0.028 s and resumed motion 8.444 s after the first fresh observation following loss, exceeding the 3 s limit. The same seed without `--profile` also failed with one contact and 10.892 s to resume motion. These runs show that the failure occurs with diagnostics disabled too. They do not measure profiling overhead. The scenario measures physical recovery in simulation time, separately from the wall time to detect the marker again.

## Reading a profile

Each scenario directory contains `control.csv` with raw events, `cpu.csv` with the user and system ticks for every process present at both boundaries, and `outcome.json` with summary metrics and scenario failures. The validator also writes the launch command and the top-level `summary.json`. The timing window starts when the scenario requests following and ends before the shutdown commands.

| Event | Meaning |
| --- | --- |
| `frame` | RGB calibration sent for each rendered pair |
| `rgb` | Original RGB publication time relayed by the ArUco subscriber on `/profile/rgb` |
| `received` | Timestamp of the small diagnostic message sent at entry to the ArUco RGB callback |
| `camera` | A valid 3D detection in the camera frame, queued for TF and reported on `/profile/camera` |
| `pose` | Target published in odometry coordinates on `/target/pose` |
| `score` | The observation selected by TargetCritic at entry to trajectory scoring, reported on `/profile/score` |
| `nav`, `cmd` | Navigation velocity on `/cmd_vel_nav` and the selected output on `/cmd_vel` |
| `loss` | Lost, stale, invalid-depth or unavailable-transform notification |

With profiling enabled, subscribe separately to `/profile/detection` for one
`sensor_msgs/msg/TimeReference` per synchronized RGB, depth and calibration
set processed by the C++ ArUco component. The RGB capture header is preserved.
`time_ref` is the node clock at detection completion, before waiting for TF.
`source` is `detected`, `lost`, `stale` or `invalid_depth`. Repeated misses each
produce a result even when `/target/status` stays unchanged. Unmatched RGB
frames produce no result. This topic is separate from `control.csv`.

The probe matches frames by their exact simulation stamp (`stamp_ns`). It measures elapsed time using DDS source timestamps on the same host (`source_ns`). The RGB subscriber forwards the original publisher time, so the probe can avoid another full image subscription. The measurement starts after rendering and ends at command publication. Physical motion is measured separately by the existing scenario checks.

The interval from `received` to `camera` includes waiting for the registered depth and camera calibration, marker detection, projection and preview publication. The camera-to-pose interval includes waiting for TF and the periodic publication timer.

The two Twist topics carry no frame identifier. After sorting the score and velocity streams by source time, the probe accepts only consecutive score, navigation and output events within one controller period (66.7 ms at 15 Hz). The two velocities must agree exactly in forward speed and yaw rate. A match also requires an RGB publication and target pose with the stamp selected by MPPI, in chronological order. This estimates the age of the observation at command publication. A controller can reuse one frame on multiple ticks. A match cannot establish that the observation changed the chosen velocity.

`command_coverage_pct` uses all mux outputs as its denominator, including stops and search commands. RGB-to-pose timing uses every matched pose. Later stages use complete command matches. Percentiles from separate stages cannot be added to recover an end-to-end percentile.

`rgb_coverage_pct` and `visibility_pct` give the percentages of observed calibration stamps with an RGB delivery to ArUco and a valid camera detection, respectively. Centering is the absolute horizontal angle from the optical axis, computed as atan2 of lateral displacement and depth. Reacquisition is the longest completed interval from a loss notification to a fresh camera observation, including time spent occluded. The outage and reacquisition counts expose unfinished intervals.

CPU usage is expressed per logical core (100% each). Host usage includes other workloads. Container usage includes the validator. The baseline composition process covers the three RTAB-Map nodes. The [expanded pipeline](composition.md) also includes depth processing and C++ ArUco. The real-time factor is elapsed simulation time divided by elapsed monotonic time.

## Predictive travel and braking

The predictive search checks the live SLAM map before travel and at each
100 ms update. It transforms nearby occupied cell centres into the current
base frame, including during turns. The forward rectangle extends 134 mm
from the origin plus an 85 mm braking allowance. Its half-width is 141 mm.
Both bounds include 10 mm of padding and half a cell diagonal. A hit
withdraws the goal through the existing cancellation path. The original
capture deadline still applies. The check uses the full configured search
speed even at rest so that stopping cannot immediately rearm travel.

The allowance is empirical for the [simulated wheels](../../src/robocell_sim/models/waffle_pi/README.md)
and [HomePath controller](../../src/robocell_sim/config/follow.yaml).
In the seed 284 paired runs, align the cancel stamp in
`navigation.jsonl` to the nearest `samples.csv` row after subtracting the
start time. Sum consecutive robot displacements until speed first falls
below 0.01 m/s. Examples at initial speeds above 0.10 m/s follow.

| Scenario | Cancel time (s) | Initial speed (m/s) | Travel after cancel (m) |
| --- | ---: | ---: | ---: |
| bends_2 | 4.48 | 0.218 | 0.0369 |
| bends_4 | 12.20 | 0.212 | 0.0356 |
| tee_right | 14.28 | 0.218 | 0.0396 |

In these examples the zero command arrived within 80 ms. At 0.22 m/s,
one 100 ms check interval, 80 ms to zero, one 100 ms wheel filter time
constant and one additional time constant for margin give 83.6 mm,
rounded up to 85 mm. The contact at 13.9 s in bends_4 invalidates that
stop as a free braking measurement. This forward check supplements Nav2.
It cannot cover unseen obstacles, localization errors, sideways sweep,
late or refused cancellation, or different hardware dynamics.
