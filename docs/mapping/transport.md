# RGB-D transport in RTAB-Map

Issue #205 compares the three standalone RTAB-Map processes at `fc4d72f` with the same nodes loaded in one multithreaded ROS 2 component container. The composed launch enables `use_intra_process_comms` on all three nodes. Both visual odometry and SLAM consume the synchronized RGB-D topic.

## Results

| Metric | Standalone | Composed | Relative change |
| --- | ---: | ---: | ---: |
| RTAB-Map CPU (%) | 99.65 | 79.37 | -20.4% |
| Whole container CPU (%) | 479.95 | 439.23 | -8.5% |
| Frame to odometry, median (ms) | 66.23 | 51.76 | -21.9% |
| Frame to odometry, p95 (ms) | 85.39 | 68.69 | -19.6% |
| Odometry publications per wall second | 13.50 | 14.41 | +6.7% |

CPU figures are time-weighted means across the three trials per variant. Latency figures are the medians of the three per-trial percentiles. Each latency comparison uses only matched frames.

| Trial | RTAB-Map CPU (%) | Container CPU (%) | RGB frames | Odometry outputs | Matched pairs | Median (ms) | p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 (A) | 98.05 | 478.32 | 582 | 534 | 532 | 66.11 | 85.39 |
| 2 (B) | 77.93 | 434.93 | 588 | 580 | 579 | 51.76 | 63.53 |
| 3 (B) | 82.37 | 449.36 | 588 | 569 | 569 | 54.75 | 77.99 |
| 4 (A) | 99.98 | 478.93 | 585 | 545 | 543 | 66.23 | 85.94 |
| 5 (A) | 100.91 | 482.61 | 584 | 542 | 540 | 67.12 | 81.97 |
| 6 (B) | 77.80 | 433.41 | 587 | 581 | 581 | 50.77 | 68.69 |

## Measurement

Each trial used an isolated Docker container workload on the same Intel Core i5-12400 with Intel graphics, MuJoCo EGL, ROS 2 Jazzy, RTAB-Map ROS 0.23.13 and Cyclone DDS. The launches ran sequentially, with three trials per variant in order A, B, B, A, A, B. Each trial started a fresh ROS graph and an empty mapping database. A used the standalone launch and B used composition.

The stationary robot observed the workshop landmarks with the cube and depth SLAM active. Both variants used the interactive camera profile, with RViz, teleoperation and the MuJoCo viewer disabled. The landmarks provide enough visual features for repeatable odometry at the starting pose.

The probe waited for visual odometry and a nonempty map, warmed up for eight more wall-clock seconds and measured for 40 seconds. For each odometry publication inside the window it matched the original RGB image by exact simulation header stamp. Latency is the difference between the two DDS publisher timestamps on the host. It starts at RGB publication, after rendering, and ends at publication on `/visual/odometry`. The probe allowed one extra second to drain subscriptions. Pair counts show the coverage of the latency measurement.

RTAB-Map CPU is the sum of user and system CPU time for the three workers or their shared process. Total CPU comes from the container's cgroup and includes the simulator, navigation, perception and the measurement probe. Both percentages use elapsed wall time as the denominator, so 100% corresponds to one logical CPU. The probe subscribed to the raw RGB image and odometry, leaving both consumers of the intermediate RGB-D image inside the component container in B.

The production camera-outage scenario also passed on the composed build with seed 175. It exercises motion and loss and recovery of synchronized frames through an external relay.

## Reproduction

Build the selected revision in an isolated Linux container with cgroup v2 and the project ROS dependencies. Use the same image, hardware and camera settings for both variants. Source the workspace in both shells. Launch the scenario in the first shell with a fresh database path for every trial.

```sh
database=$(mktemp -d)/rtabmap.db
ros2 launch robocell_sim follow.launch.xml \
  fake_target:=true scan_source:=depth slam:=true depth_cloud:=true \
  interactive_rgbd:=true headless:=true rviz:=false teleop:=false \
  landmarks:=true seed:=205 duration:=160 rtabmap_database:="$database"
```

Start the probe alongside the launch in the same container. Use the probe from the issue branch for both builds. Set `--workers 3` for the standalone launch and `--workers 1` for composition. End the launch after the probe prints its JSON result.

```sh
python docs/mapping/transport.py --workers 1 --seconds 40
```
