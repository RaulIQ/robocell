# Predictive recovery as the map becomes available

Six seed-284 runs on branch 289 exercised the same production code. **Both
complete-map controls recovered. Neither camera-only ideal run established
ordinary Follow or issued a forecast.** Live depth SLAM recovered ID 0 and
resumed Follow in the double bend without predicting either turn. In the
single bend it produced 13 paths, all rejected.

These runs localize three different failure points. The partial grid left
the robot disconnected from visible floor. Live mapping provided connected
floor, then exposed a clearance problem near the capture, a delay between
map revisions and planning, and a mismatch between the planner route and
the permitted passage. One run per condition cannot establish reliability.

## Question and controls

Does a progressively observed, correctly registered static map support
safe predicted travel and timely recovery? The hypotheses were that
incomplete knowledge alone could prevent recovery (A), that only live
reconstruction or localization would prevent it (B), that successive bends
would exhaust prediction (C), or that the current complete-map control
would regress (D). The baseline and scoring rules are in [trials](trials.md)
and the [protocol](protocol.md).

Both fixtures start the robot at (−2.1, −2.5) m and the cube at
(−1.1, −2.2) m, facing east. The cube turns north at (0.10, −2.20).
The single route ends at (0.10, −1.37). The double route turns east there
and ends at (1.30, −1.37). The original controller caps commands at
0.26 m/s and 1.5 rad/s. The native 14.7 Hz RGB-D detector tracks ID 0.
The relay withholds actual detections in [2.4, 10.4) or [2.4, 14.4) s.
Depth sensing continues. These are controlled delivery outages with
possible additional physical occlusion. Durations are 33 and 41 s.
Stand-off is 1 m and expiry is 16 s after the last fresh capture.

- **Full** rasterizes static MuJoCo wall boxes at 5 cm in a 128 × 148 grid
  with origin (−1.1, −2.7) m in `map`. Wheel and gyro odometry use the
  fixed identity `map ← odom` transform.
- **Partial** uses that same geometry, transform and localization.
  [The simulator](partial_map.py) starts with −1 everywhere and casts a
  ray to each eligible unknown cell centre at 4 Hz. It rotates the MJCF
  depth mount (0.076, −0.015) m by the measured robot yaw and subtracts
  the spawn translation. The forward-facing camera has 40° vertical and
  65.81° horizontal field of view. Radial limits are 0.45 m (D415 minimum)
  and 3 m (mapping limit). Grid crossings include the blind zone. The
  first wall blocks farther cells. Corner touches block conservatively.
  Revealed cells retain their source value. This planar model ignores
  height, pitch, roll, moving occluders, noise and individual depth frames.
- **Live** runs standard RTAB-Map depth SLAM, cloud registration, visual
  velocity fusion and the EKF with a fresh database. Its map can resize,
  change cell labels and shift relative to odometry. Its ray clearing
  and robot coverage differ from the centre-based camera model.

The two ideal modes use the existing external-map launch profile, which
keeps map-based navigation active and omits RTAB-Map and RGB-D odometry.
Only the observation simulator and evaluation read fixture geometry.
The cube controller uses truth to drive the cube. Robot decisions use
detector observations. The ray caster receives only the robot pose,
calibration and static grid. [Predictive](../../src/robocell_sim/robocell_sim/ros/implementations/pose/predictive.py)
and frontier selection consume `/map`. Home NavFn normally receives
`/home/map` through [Charted](../../src/robocell_sim/robocell_sim/charted.py),
which also marks the driven footprint free. Partial bypasses this
augmentation and republishes the same masked grid to Home at 2 Hz.
Identical source grids were found for all 68 and 84 Home messages.
No previously known cell changed.

[Home](../../src/robocell_sim/config/home.yaml) tracks unknown space,
disallows planning through it and inflates static obstacles. The raw
unknown label survived on both inputs. In the published costmap, 72
and 45 hidden cells respectively had cost 99 next to observed walls.
All other hidden cells retained −1. None became free in any recorded
snapshot or update. Thus exact preservation of −1 stops at inflation.
The costmap adds exclusion around visible walls without revealing hidden
floor. The independent navigation scan and collision checks stayed active.

## Recovery and motion

Times are scenario seconds. A dash means no qualifying observation or
measurement. Loss duration ends at fresh recapture. Latency ends at
accepted ordinary Follow. Travel sums robot sample segments between the
last capture and the earlier of recapture and deadline. A missing return
leaves duration censored. Each row recorded zero contacts.

| Mode | Bends | Validator | Last | Fresh | Follow | Loss | Latency | Deadline | Expired | Travel m | Withheld |
|---|---:|---|---:|---:|---:|---:|---:|---:|---|---:|---:|
| Full | 1 | Pass | 2.368 | 15.492 | 15.560 | 13.124 | 13.192 | 18.368 | No | 1.637 | 88 |
| Full | 2 | Pass | 2.392 | 14.428 | 14.520 | 12.036 | 12.128 | 18.392 | No | 1.403 | 114 |
| Partial | 1 | Fail | 2.372 | — | — | ≥16 | — | 18.372 | Yes | <0.001 | 72 |
| Partial | 2 | Fail | 2.148 | 16.020 | — | 13.872 | — | 18.148 | No | <0.001 | 73 |
| Live | 1 | Fail | 2.368 | — | — | ≥16 | — | 18.368 | Yes | 0.327 | 79 |
| Live | 2 | Pass | 2.352 | 15.068 | 15.480 | 12.716 | 13.128 | 18.352 | No | 0.321 | 88 |

The validator accepted all six scheduled gaps as valid outages. The
partial fixtures failed to establish pre-loss Follow, so neither measures
recovery from an already moving follower. Partial single also had its
only bend vertex known before loss. The second vertex was unknown at loss
in partial double and live double. The first vertex was known in every
run, even where the outgoing corridor was still hidden.

## Forecasts and navigation

Errors in metres use [comparison.py](comparison.py). Each complete 100 ms
bin starts at or after the 500 ms freshness limit. Only its last aligned
estimate counts. The effective window ends at fresh return or expiry.
Stand-off is median absolute error along the directed route. Forecasts
count target reports in the window, including repeated timestamps (172
distinct stamps for full single). The planner counts concern target
requests. A returned path can fail subsequent validation.

| Mode / bends | Forecasts | Bins covered | Median / max | Stand-off | NavFn requests / returned / failed | Validated / rejected | Distinct viewpoints |
|---|---:|---:|---|---:|---|---|---:|
| Full 1 | 173 | 124/126 | 0.106 / 0.650 | 0.848 | 1 / 1 / 0 | 1 / 0 | 0 |
| Full 2 | 160 | 114/115 | 0.620 / 1.235 | 1.198 | 1 / 1 / 0 | 1 / 0 | 0 |
| Partial 1 | 0 | 0/155 | — | 1.970 | 0 / 0 / 0 | 0 / 0 | 0 |
| Partial 2 | 0 | 0/133 | — | 1.932 | 0 / 0 / 0 | 0 / 0 | 0 |
| Live 1 | 0 | 0/155 | — | 1.430 | 14 / 13 / 1 | 0 / 13 unsafe | 1 |
| Live 2 | 0 | 0/122 | — | 1.386 | 0 / 0 / 0 | 0 / 0 | 1 |

Maps count receptions including startup and repeated publications.
Cell counts describe the final grid. Cancellation requests count
Predictive reservation reports. Terminals count distinct navigation
UUIDs over the whole run through shutdown. All recorded terminal states
were canceled (5). They include ordinary Follow handoffs. No operator
cancellations or spins occurred.

| Mode / bends | Maps / distinct cell arrays | Free | Occupied | Unknown | Cancel requests / terminals |
|---|---:|---:|---:|---:|---:|
| Full 1 | 137 / 1 | 16443 | 2501 | 0 | 8 / 11 |
| Full 2 | 169 / 1 | 15941 | 3003 | 0 | 25 / 27 |
| Partial 1 | 137 / 1 | 788 | 25 | 18131 | 0 / 0 |
| Partial 2 | 169 / 1 | 827 | 17 | 18100 | 0 / 0 |
| Live 1 | 4 / 4 | 842 | 91 | 2667 | 1 / 2 |
| Live 2 | 24 / 23 | 1450 | 128 | 4461 | 2 / 3 |

### Bend timing

The first known vertex uses the protocol's 150 ms pose registration.
Zero means known by scenario start. A qualifying path must approach and
leave the vertex in the same validated plan. Robot passage can occur
after Follow resumes. No hidden bend first became known during these
recordings, and no qualifying retrospective turn was observed.

| Mode | Route bends | Vertex | First known | First qualifying path | Target | Robot | Predicted before passage |
|---|---:|---:|---:|---:|---:|---:|---|
| Full | 1 | 1 | 0 | 3.160 | 7.004 | — | Yes |
| Full | 2 | 1 | 0 | — | 7.022 | 17.220 | No |
| Full | 2 | 2 | 0 | — | 12.048 | 21.360 | No |
| Partial | 1 | 1 | 0 | — | 7.500 | — | No |
| Partial | 2 | 1 | 0 | — | 7.198 | — | No |
| Partial | 2 | 2 | — | — | 12.226 | — | No |
| Live | 1 | 1 | 0 | — | 7.930 | — | No |
| Live | 2 | 1 | 0 | — | 6.986 | 23.300 | No |
| Live | 2 | 2 | — | — | 11.988 | 28.000 | No |

## What stopped recovery

### Complete controls

The single-bend control on `4535fb1` travelled 1.634 m, resumed at
15.260 s and scored 0.101 m median error (120/122). The repeat's 51-point
NavFn result led to a prospective turn and a valid stand-off. The
two-bend control on `3b620bd` travelled 1.516 m, resumed at 14.520 s and
scored 0.619 m (113/115). The repeat validated a path at 3.020 s to
(3.425, 1.125) m in map coordinates. Its diagonal again missed both
geometric turn tests. Both controllers executed predicted travel without
contact. Neither repeat shows a recovery regression after the Lookout
and Recovery changes. The travel differences remain single-run observations.

### Partial maps stall before planning

Both traces start in `waiting`. Neither records a navigation action.
The camera's minimum range leaves a gap between the base and the first
visible floor. At the first sustained hold (2.950 and 2.860 s), the base
mapped to unknown (21, 53). The nearest free cell (31, 49) was 10.77 cell
steps away. [Boundary](../../src/robocell_sim/robocell_sim/robot/implementations/following/boundary.py)
cannot find a connected ordinary Follow goal.
[Lookout.reached](../../src/robocell_sim/robocell_sim/robot/implementations/following/lookout.py)
can seed from immediate free neighbours. Replaying the measured poses
and detector history yielded empty reachable sets and no alternative view.

The last captures at (53, 60) and (50, 60) had free 3 × 3 neighbourhoods.
[Passages](../../src/robocell_sim/robocell_sim/robot/implementations/following/passages.py)
and [Junction](../../src/robocell_sim/robocell_sim/robot/implementations/following/junction.py)
visited 653 and 739 cells, finding one arm and two frontier groups each.
With an unknown robot cell, the frontier waypoint set was empty.
The decision stayed `unknown`. No stand-off reached the controller.
Stationary cameras saw the same cells throughout. Double also had
delivery jitter. The 2.284 s exposure arrived 576 ms late and failed
freshness. ID 0 returned at 16.020 s, releasing the search without
an accepted Follow action.

### Live single changes from a blocked start to an unsafe route

At 3.060 s the start (41, 23) was free but (42, 22–24) were occupied.
The survey visited 483 cells and found one arm and two frontier groups.
[Mapped](../../src/robocell_sim/robocell_sim/ros/implementations/pose/mapped.py)
selected an approach at (29, 17), or (0.95, 0.00) m. Travel stopped
after 0.327 m. Navigation cancellation completed at 4.540 s.

The 4.480 s grid cleared the 3 × 3 margin. A 507-cell survey found one
passage and selected (58, 26). At 4.490 s the first request ran from
(1.563, 0.297) to (2.400, 0.450) m. The 4.300 s costmap still assigned
99 to the start. Home received the revised grid at 4.560 s, when
Predictive reported `failed`. The launch log records a tolerance failure.
The 5.680 s costmap update showed cost 0 there. These samples bracket a
synchronization delay. They cannot establish the exact internal cost
at every action callback.

At 5.560 s NavFn returned a 36-point route. At 5.660 s validation
reported `unsafe`. All 13 returned paths were identical. In replay,
the segment from (1.725, 0.325) to (1.775, 0.375) reached (46, 25).
Its 3 × 3 square was free but the cell lay outside the arm retained by
[Wave](../../src/robocell_sim/robocell_sim/robot/implementations/following/wave.py).
[Clearance](../../src/robocell_sim/robocell_sim/robot/implementations/following/clearance.py)
requires both conditions. [Recovery](../../src/robocell_sim/robocell_sim/robot/implementations/following/recovery.py)
retried at roughly one-second intervals through 17.670 s. The last raw
map arrived at 4.480 s. The final survey still offered a direct passage,
so the fallback observation was never selected. Offline Lookout could
offer (29, 23) under its approach rule. Whether a move there would
supply new usable depth remains untested. No stand-off passed validation.
The owner trace records expiry at 18.320 s on the latest robot sample.
The deadline was 18.368 s and the release report was stamped 18.460 s.

### Live double reacquires while holding

The same occupied neighbours triggered a view at (0.95, 0.00) m at
2.980 s. The 4.440 s grid cleared the immediate capture margin.
At 4.450 s the survey visited 627 cells, identifying one arm and two
frontier groups. Ordinary viewpoint selection returned no candidate.
Navigation canceled at 4.500 s and the robot held until the fresh return.
No map arrived between 4.440 and 16.220 s. The alternate approach rule
could offer (29, 22) offline. Actual motion was 0.321 m before return.
The cube moved back into view. Follow then resumed and the robot crossed
both turns. This passes reacquisition and provides no evidence of a
forecast through either bend.

For live single and double the final pre-hold map corrections were
(0.00549, 0.00090, −0.00430) and (0.00241, 0.00066, −0.00364) in metres
and radians. Filtered base poses in odometry were (0.362, 0.036, 0.102)
and (0.350, 0.037, 0.122). Maximum sampled map-position discrepancies
against robot truth during loss were 5.4 and 5.1 mm. A large translation
error is unsupported. Small rotations, timestamp skew and cell boundaries
can still affect target projection. The occupied cluster near the last
capture falls on the ideal corridor floor. Its sensor origin remains
unresolved.

### Why the historical retries failed

The archived `0a04745` recording contains only two raw grids. The second
arrived at 2.860 s. At 2.920 s the planner returned 31 points from the
requested (1.56223, 0.30084) to (2.20000, 0.20000) m. On the newer grid,
the first returned vertex (1.575, 0.325) maps to (42, 24), adjacent to
occupied (43, 23) and (43, 24). It fails the margin even though the
requested start (41, 23) passes. The first `unsafe` report arrived at
3.020 s. The launch log contains 15 further tolerance failures between
the same rounded endpoints, with no new raw grid.

A separate replay sent each saved grid to the installed Home planner
in isolation, with the original endpoints and a static base transform.
The earlier grid reproduced **all 31 coordinates exactly**. Its start
cost was 0. The later grid reproduced the abort with no path. Its start
cost was 99, with adjacent inflated cells and a free goal. This supports
an older planning snapshot followed by validation on the new grid and
then repeated planning against inflation. The historical costmap was
never recorded, so the exact handoff remains inferred. The partial trials
stopped before NavFn. The new live single run instead failed once in
NavFn and repeatedly at the passage boundary.

## Visual evidence

White is known free floor, navy is observed occupancy and grey is
unknown or outside the current grid. **Offline truth** is blue for
the robot and orange for the cube. **Production evidence** uses dashed
purple for the validated path, magenta dots for forecast positions,
diamonds for returned planner endpoints, teal dots for stand-off goals
and green triangles for frontier observation goals. History accumulates
through the panel time. Blank layers indicate absent evidence. The view
is cropped to the corridor. Later panels retain earlier decisions for
comparison. No hidden walls are drawn over the observations.

The following separate visibility check places the camera at three
prescribed robot poses in the L corridor. It exercises progressive
discovery independently of the stationary partial runs.

![Successive camera views revealing 813, 1028 and 1145 cells](results/views.png)

### Full maps

![Full single bend, with a validated northbound prediction](results/full-single_bend_outage.png)

![Full double bend, with a diagonal forecast](results/full-double_bend_outage.png)

### Partial maps

![Partial single bend, showing the blind gap and timeout](results/partial-single_bend_outage.png)

![Partial double bend, showing a stationary robot and fresh return](results/partial-double_bend_outage.png)

### Live maps

![Live single bend, observation, planning failure and unsafe result](results/live-single_bend_outage.png)

![Live double bend, observation and return during a hold](results/live-double_bend_outage.png)

## Reproduction and evidence

Production Python matches `0a047450ee1b26f9c6d8107bec4af629c07494c3`.
Both full runs used `8110b02cd4196803d98e5a80b0268d2af8d3f0b6`.
Partial and live used `3b690d28216f00a3639e4fb44344308f47e7b84c`.
All six source diffs are empty. The later revision adds the experimental
publisher and conditional launch wiring. Analysis used
`72ba8ad6989421c69f24ecf7502696c3ffa9560e`.

The following commands reproduce the matrix in a fresh checkout of
the reporting revision. The original output root was
`log/289/comparison`. Use a new directory for every matrix. Each
validator call creates a fresh launch, output directory and database
where applicable. The loop retains failures and continues.

```bash
docker compose run --rm -T dev python -m colcon build --packages-up-to robocell_sim
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  root=$(mktemp -d log/289-repeat.XXXXXX)
  echo "$root"
  for mode in full partial live
  do
    flags=()
    if [ "$mode" != live ]
    then
      flags=("--$mode-map")
    fi
    for scenario in single_bend_outage double_bend_outage
    do
      python -m docs.following.validate --scenario "$scenario" --predictive \
        "${flags[@]}" --seed 284 --domain 89 --output "$root/$mode/$scenario" \
        || echo "Check $mode $scenario"
    done
  done
  python -m docs.following.map_comparison "$root"
'
```

Local evidence is under `log/289/comparison/<mode>/<scenario>/`.
Each mode retains its original `invoke.sh`. Inspect `summary.json`,
`source.diff`, `scenarios.json` and the nested scenario directory's
`command.txt`, `navigation.jsonl`, `samples.csv`, `events.json`,
`launch.log` and `outcome.json`. The root contains `scores.txt`,
`all-diagnostics.txt`, `historic-0.json` and `historic-1.json`.
Local auxiliary scripts `scan.py`, `diagnose.py` and `replay.py` count
actions and travel, replay the recorded detector history through Search,
Mapped and Junction, and reproduce the archived planner calls respectively.
The original recordings remain under `log/289/<revision>/`.

The build and all 1,585 pytest tests passed. Colcon reported 1,386
checks with zero failures, including CTest entries. A stale
`follow_slam.launch.xml` symlink in the build tree caused a scanner
warning. Reading the current CTest and xUnit outputs in isolation
confirmed the same total. All five EO checks passed using a read-only
pytest-eo 0.7.0 environment from the integration checkout.

## Interpretation and next experiment

The result supports A only for a camera-only map with an unobserved
near field. It leaves progressive following from connected floor open.
B lacks a successful partial control. C and D do not match these runs.
The single and double routes give the camera different chances to see
the moving marker again.

First investigate the connectivity assumption shared by Boundary and
Lookout. Repeat the double bend with the same initial conditions and a
separate, measured free-floor observation connecting the footprint to
the first visible region. Verify ordinary Follow starts and the second
vertex stays unknown at loss. Compare with the preserved camera-only run
using the original gates. Then replay live single with the same pose
history and logged grids, synchronizing each NavFn request to its Home
costmap revision. Compare the resulting path against the same Wave arm.
This separates synchronization from corridor selection before changing
any safety or prediction logic.
