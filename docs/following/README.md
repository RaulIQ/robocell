# Dynamic ArUco following

The suite validates the production RGB-D, ArUco, approach-goal and
Nav2/MPPI chain in MuJoCo without SLAM. It starts following only after the
wheel feedback is available, Nav2 is ready and one second of navigation scans has
arrived. Scenario time starts after prop command discovery, and every run
has simulation and wall-clock bounds. Ground truth is used only for
metrics, never for robot control.

For a headless exercise of the decision code, run the [RoboCell Lite benchmarks](lite.md).

## Interactive following

The default `docker compose up` starts cube mode with depth SLAM. The orange
cube carries ArUco marker 0 and starts to the right of the robot, outside the
camera's initial field of view. Select **Robot** or **Cube** in the control
panel to route the arrow keys. Release and press the keys again after
switching. Bring the cube into view and choose **Follow cube**. The robot
uses the camera to estimate the target position and Nav2 to plan a path.
**Cancel follow** ends autonomous following. With SLAM active, **Home**
ends following and returns to the initial map pose. Use **Cancel home**
to interrupt the return.

To try RViz goals without SLAM or a static map, start follow mode.

```console
ROBOCELL_MODE=follow docker compose up
```

In RViz, choose **Nav2 Goal** to start, then use **2D Goal Pose** to move
the active target. Pick a position in known free space and drag to set its
heading. Use **Cancel** in the **Navigation 2** panel to end the goal.
Manual commands take priority while the control panel sends them. Nav2
uses the depth-derived `/scan/navigation` for obstacle avoidance.

With depth scans, requesting localization or recovery enables SLAM by
default. Plain follow mode still starts without SLAM. Set
`ROBOCELL_LOCALIZE=true` to use an existing map or `ROBOCELL_RECOVER=true`
to enable recovery while mapping. See the [mapping guide](../mapping/README.md)
for database selection. Localization and recovery are mutually exclusive.
Both require depth scans in mapping, follow or cube mode. In follow mode,
ROS rejects an explicit `slam:=false` with either option before starting
the simulator.

To launch with depth SLAM in a built ROS workspace, run the command below.
Add `fake_target:=true` for the cube and `corridor:=true` for the
U-shaped corridor. Set `following_distance:=0.8` to change the default
1 m stand-off distance.

```console
ros2 launch robocell_sim follow.launch.xml slam:=true
ros2 launch robocell_sim follow.launch.xml corridor:=true slam:=true fake_target:=true
```

RTAB-Map publishes the global `/map`. Nav2 keeps its rolling costmaps in
`odom`. When the cube is in unknown space, Follow can choose a reachable
frontier and resume ordinary following when it has a known route to the
stand-off point.

The **ArUco target** panel displays the marker outline and ID on
`/camera/aruco/image_raw`. Both detectors [prepare previews on demand](composition.md#aruco-previews-on-demand).
Opening or closing the panel leaves camera-derived positions on
`/target/pose` and detection status on `/target/status` active. In RViz the
cyan sphere shows the estimate, and the orange cube shows simulated
ground truth. Keep the cube in reachable space, as it can pass through
objects.

## Target timestamps

The camera, detection status, approach planner and Search use the RGB
capture timestamp. An observation is fresh from 10 ms ahead of the
simulation clock through 500 ms behind it, including both endpoints.
Pausing simulation pauses aging. Transforming or republishing a pose
preserves the original timestamp.

The planner only publishes new direct goals from fresh observations.
Follow can still use a previously published goal until its age reaches
one second. The planner accepts observations into its cache for that same
interval so Search can start from a cached sighting. Both allow 10 ms
of clock skew. Search expires at `search_timeout` seconds after the last
capture, independently of the goal lifetime. Search viewpoints carry
their own publication times and cannot extend that deadline.

### Motion at loss

`Motion` reads the current Search history in `odom`. It keeps the last
finite position and its RGB timestamp separate from the velocity estimate.
A new Follow request can reuse one eligible observation, which cannot
supply a velocity on its own.

The fit uses the shortest suffix with at least three captures spanning
250 ms and at least 10 cm of displacement. Gaps over 500 ms separate
losses. The displacement threshold matches the existing stationary check.
A recent turn determines the direction once the new leg supplies enough
evidence. Shorter turns may still mix both legs.

For each axis the least-squares line passes through the last observation.
The slope is the sum of time offset times position offset divided by the
sum of squared time offsets, with time in seconds. The two slopes give
velocity in m/s. Its magnitude gives speed. A point more than 3 cm from
the fitted position at its capture time invalidates the fit. Noise at
the last capture can bias both slopes.

A change in the visible marker surface can shift the observed point.
If the fit fails, check only the largest step in the last 250 ms.
The preceding observations must support a valid fit on their own.
Each later position must differ from that fit by more than the 3 cm
error limit and less than the 10 cm minimum for independent travel.
The gap across the step and the time from the first shifted observation
to the last must each be under 250 ms. Estimate a constant shift by
averaging the offsets from the preceding fit at all shifted captures.
Each offset must be within 3 cm of both the mean and its predecessor
in the shifted group. Travel after the step must exceed 3 cm. Each
interval must show more forward than lateral travel and agree more
closely with the preceding velocity than with a stationary target.
These checks retain the preceding velocity at the actual last position
and timestamp. A stop with noise resembling continued motion may be
indistinguishable from a genuine shift. Insufficient or inconsistent
evidence yields zero velocity marked invalid. The recorded trail and
deadline stay unchanged.

## Acceptance

The limits are fixed in `scenarios.py` before the run:

| Check | Limit |
| --- | --- |
| Robot contacts | 0 in every scenario except the deliberate pallet collision |
| Median steady following distance | 0.7–1.3 m |
| Obstacle reaction | At most 1.0 s |
| Stop after the last valid observation | At most 1.5 s |
| Recovery after a fresh observation | At most 3.0 s |
| Unreachable target | Stop without contact |

The robot starts at `(-2.1, -2.5, 0)` and the target at
`(-1.1, -2.5, 0.2, 0)`. The raised target remains visible above the low
pallet. `moving_stop` moves and then stops the target.
`crossing_obstacle` moves an obstacle perpendicular to the robot's path.
In `loss_recovery`, the robot follows a moving cube. An obstacle enters
the line of sight from the side, stays there for four seconds and
backs out along the same path. `unreachable` moves the target through
the east wall.

Distance is the median over 18–23 s. Reaction is the time to braking or a
significant course change, including a response already in progress within
the preceding two seconds. Stopping ends when physical speed is at most
0.02 m/s. Recovery ends when physical speed exceeds that threshold after
a fresh observation. The unreachable check requires a stopped robot at the
end; target loss is not required there.

## Results

The historical measurements below used a different occlusion path.
The obstacle moved along the camera axis and passed through the cube.
With the side crossing and seed 174, the robot stopped in 0.75 s and
resumed motion 0.85 s after the next detection, with no contacts.

Seed 174, one run per scenario with direct ROS control:

| Scenario | Contacts | Distance, m | Reaction, s | Stop, s | Recovery, s | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| moving_stop | 0 | 1.161 | — | — | — | PASS |
| crossing_obstacle | 0 | — | 0.000 | — | — | PASS |
| loss_recovery | 0 | — | — | 0.098 | 0.450 | PASS |
| unreachable | 0 | — | — | — | — | PASS |

All four scenarios passed. The zero reaction means braking had already
started when the obstacle entered the measured corridor.

See the [machine-readable summary](results/summary.json),
[generated report](results/report.md),
[trajectories](results/trajectories.png),
[distance plot](results/moving_stop.png) and
[loss/recovery plot](results/loss_recovery.png). Raw commands, launch logs,
CSV samples and event timestamps remain in `log/follow-174-ros` and are not
versioned.

See [hidden marker fixtures](trials.md) for controlled turns and junctions.
See [supplemental physical Spin trials](rotations.md) for the separate fork series.

## Reacquiring the cube around a corner

With SLAM and Follow active, the robot keeps the past 1.5 seconds of target
observations in odometry. It transforms both ends of that interval into the
current map together when it chooses a search direction. The robot waits
for another sighting if the target moved less than 10 cm, its last position
is at most 12 cm beyond the requested stand-off, and the robot faces it
within 0.25 radians. Moving forward in that situation could drive into
the obstacle hiding the marker.

Otherwise, including when the marker disappears near the edge of the
image, the robot chooses a connected free viewpoint near the last track.
It scores positions by the visible portion of the projected corridor and
estimated travel time. On an incomplete map it can use a reachable frontier.
Nav2 drives to the viewpoint and turns the camera along the track. A fresh
detection of the configured marker restores the ordinary stand-off goal.

The `search_timeout` launch argument defaults to 16 simulated seconds from
the last observation. STOP and Cancel follow cancel the active Nav2 goal.
When the deadline expires, the robot cancels navigation and stops.

```bash
python -m docs.following.validate --scenario corner_reacquisition --visual-fusion \
  --seed 192 --output log/corner-192
```

In this fixture the cube drives behind a fixed cabinet. Ground truth verifies
that the cabinet blocked the line of sight and that the robot changed position
while the marker was hidden. The scenario requires a fresh observation, an
ordinary follow goal after reacquisition, zero contacts and a median distance
of 0.7–1.3 m during seconds 39–44.

Seeds 192 and 193 reacquired ID 0 in 9.57 and 7.53 seconds, respectively.
The robot moved 1.13 and 0.72 m from its position at loss and resumed following
at median distances of 1.16 and 1.17 m. Neither run recorded contact.

Use `--scenario corner_timeout` to exercise a two-second search deadline.
Use `--scenario corner_cancel` to send STOP during the search. Both checks
measure whether the robot stays at rest through the end of the run.

### Follow through the U-shaped workshop corridor

Drive the floor-level cube through the east opening, across the north leg and
out through the west opening. The test driver issues motion commands only
to the cube. Follow uses ArUco, RGB-D odometry, depth SLAM and Nav2 with
the interactive workshop camera profile (native resolution at 14.7 Hz).

When there is enough observed motion to locate a stand-off point along the
cube's trail, Follow uses regulated pure pursuit to steer along the planned
path to that point. It keeps an intervening bend as a waypoint. Direct
approaches use MPPI with camera alignment. During a search, reaching a
viewpoint with the cube still hidden triggers another attempt within the
original search deadline.

Run each scenario in the built development container with a new output directory.

```bash
python -m docs.following.validate --scenario corridor --seed 202 --output log/corridor-202
python -m docs.following.validate --scenario corridor_occlusion --seed 201 --output log/corridor-occlusion-201
```

Both scenarios check four ordered sections for each body, zero robot contacts,
a fresh detection at the exit and a median final distance of 0.7–1.3 m.
The ordinary route commands 0.16 m/s. On the second route the cube runs
at up to 0.26 m/s for 1.4 m along the inside of the first bend, then returns
to 0.16 m/s. This scenario also requires the inner wall to intersect the
camera-to-cube sightline while the marker is lost, followed by a fresh
observation and a follow goal.
The scenario directory contains the truth trajectories in `samples.csv` and
the visibility changes, Nav2 plans and action statuses in `navigation.jsonl`.

In the initial 30 Hz headless diagnostic run, seed 201 stopped at the first
bend while the cube completed all four sections. The robot finished 5.78 m
from the cube. With the fix and the interactive 14.7 Hz camera profile,
seed 202 completed the ordinary route at a median final distance of 1.16 m.
On the tighter route the robot reacquired the cube after 6.42 s with seed
201 and 6.83 s with seed 202. In all three runs the robot completed all four
sections without contact and tracked the cube at the west exit.

### Recover from a blocked search route

After a route failure, Nav2 waits one simulated second and replans to the
same viewpoint. If that attempt also aborts, Follow excludes positions
within 0.2 m of the failed viewpoint for this loss and selects another
reachable viewpoint or frontier. A fresh sighting restores ordinary Follow.
All attempts share the original search deadline.

Run the regression in the development container:

```bash
python -m docs.following.validate --scenario blocked_search --visual-fusion \
  --seed 192 --output log/blocked-search-192
```

The fixture temporarily extends the robot's left footprint to 0.75 m in the
local costmap beside the cabinet. This makes the production controller reject
the route. The validator restores the normal footprint on the failed viewpoint
notification and checks for a controller abort, a new navigation action before
the deadline while the marker is still hidden, and zero physical contacts.
For seeds 192 and 193, Nav2 accepted the replacement goal 0.22 s and 0.12 s
after the failed viewpoint notification. Both runs reacquired marker 0.

### Planning beyond the last sighting

The prediction adapter asks `/home/compute_path_to_pose` for a `GridBased`
path in `map`. Both ends use the same map transform. With `use_start=true`,
the start is the last observed target position. Follow and Search use the
other planner, whose rolling 8 × 8 m window in `odom` follows the robot
and uses local sensor observations. A hidden bend can lie outside it.
The Home planner instead tracks the full nonrolling `/home/map`.

Home fills some unknown space along the robot's measured trail. A returned
path must therefore also pass a check against the original SLAM grid.
Each vertex and every intervening cell must lie in the selected passage
with a known-free margin of at least 5 cm, rounded up to whole cells.
The check includes both side cells on a diagonal step. This conservative
rule can reject a narrow bend. Inflation and the robot footprint used by
Home can also prevent NavFn from finding a path for a smaller target.
The path approximates motion and does not authorize driving the robot.

The caller supplies the Follow ID, capture time, planning attempt and
map revision including the transform snapshot. A different ticket or
an expired simulation deadline invalidates the answer. Cancel the old
request on a change and wait for `released()` before retrying or handing
the planner to Home. Even late acceptance triggers cancellation. Rejection
or a terminal result releases the slot. A missing terminal acknowledgement
keeps it reserved. The adapter sends no navigation or velocity commands.

Run the installed ROS planner test from the built development environment
in an isolated ROS domain.

```bash
source install/setup.bash
python -m pytest -q docs/following/test_target_plan.py
```

The test places the robot at (0.625, 1.125) m and the target at
(5.125, 1.125) m on a 10 × 5 m grid. On Jazzy the first NavFn vertex
was (5.100, 1.100) m. The path passed the end of a 3 m wall and reached
the waypoint on the opposite side. The adapter accepts up to 10 cm of
endpoint discretization, checks both connecting segments and preserves
the exact requested endpoints for distance interpolation. A goal at
x = 11 m is outside the grid and fails before dispatch.

## Map expansion

The `map_expansion` scenario runs for 40 seconds with depth-only sensing.
The scenario limits occupancy mapping to 2 m so the camera can
observe the cube before its approach point enters the map. At 3.6 m the
marker spans about 32 pixels inside a 40-pixel cube face. The C++ detector
uses `minMarkerDistanceRate = 0.015` to keep these outlines separate in OpenCV 4.6.

The cube then moves toward the robot. With SLAM enabled, direct following
adds the distance the cube moved toward the robot over the last 1.5 seconds
to the stand-off. Both observations use the current robot position so the
robot's own motion does not increase this margin. While the stand-off
approach point is unknown, the approach node
offers a reachable frontier toward it. When a known free route connects
the robot to the stand-off point, ordinary following resumes. The scenario
requires map growth and evidence of both goal modes. The planner publishes
`direct`, `trail` or `frontier` on `/follow/goal_mode` for each map-guided
goal. Only `frontier` and `direct` count toward this check while the robot
is at least 1.3 m from the cube.

```bash
python -m docs.following.validate \
  --scenario map_expansion --seed 174 --output log/map-expansion-166
```

## Return home

The panel and headless scenarios use the same navigation client. The panel
renders its status and owns the button labels. Both clients discard older
goals across Follow and Search transitions. Goal age and the 25-second
localization recovery deadline use simulation time. Home waits
for Follow or Search to release its goal. During localization recovery the
client cancels Home and waits for both the result and a fresh map transform.
When recovery succeeds, it sends the original map pose once. Stop, failed
recovery or a stale transform cancels the request.

The `home_return` scenario follows the cube for 12 seconds, requests Home at
14 seconds and gives the robot the rest of a 45-second run to return. It passes
only when the final position is within 0.25 m of the initial pose, the map
keeps growing and no contact occurs. Nav2 must also report success. The
report records the largest measured localization error during the run as
`peak_map_error_m`. This captures drift that a later map correction can
hide in the final position.

```bash
python -m docs.following.validate \
  --scenario home_return --seed 174 --output log/home-return
```

To exercise the cube profile's camera cadence and visual velocity fusion
without opening the panel, add `--interactive-rgbd --visual-fusion` and
choose a fresh output directory.

Two sequential runs with software rendering and visual fusion completed
without contact. Both used fresh databases and the same 45 s deadline.

| Seed | Camera cadence | Peak localization error | Final distance to Home |
| --- | --- | ---: | ---: |
| 174 | Interactive | 3.8 cm | 11.6 cm |
| 175 | Headless default | 6.1 cm | 14.4 cm |

In the second run, a delayed depth scan caused one local costmap timeout.
Nav2 retried and completed the goal. The runs use different seeds and do
not isolate the effect of camera cadence.

Home replans once a second on `/home/map` and follows the path with Nav2's
regulated pure pursuit controller. The map fills unknown cells along the
robot's recorded trail and preserves known obstacles. The behavior tree
keeps the home goal fixed even when the camera sees the cube. It can back
up once by 0.15 m to recover from a planning failure.

For an earlier run, see the [summary](results/home-return-summary.json),
[report](results/home-return-report.md),
[trajectory](results/home-return-trajectories.png) and
[final map](results/home-return-map.png).

## Visual velocity in the EKF

Depth SLAM launches enable visual fusion by default in `follow.launch.xml`
or `mapping.launch.xml`. Set `visual_fusion:=false` for a wheel-only comparison.
A successful RGB-D registration supplies forward velocity. The EKF takes yaw
rate from the wheels and IMU.

When the wheels indicate straight travel at 0.1 m/s or faster, two
consecutive camera speeds below 0.04 m/s in magnitude confirm forward
slip. Both frames must be at most 0.65 s old. Once slip is confirmed,
a visual speed between 0.04 m/s and half the wheel speed leaves those
two frames in place without refreshing them. At half the wheel speed
or above, the relay immediately restores normal wheel weight. It also
restores normal weight when either frame expires or tracking is lost.
The EKF keeps 0.7 seconds of history to process visual measurements at
their original capture times.

Both `collision_home` commands use the operator's 14.7 Hz RGB-D profile
at native resolution, including in headless mode. Compare on fresh maps
with the same seed and continuous mapping profile:

```bash
python -m docs.following.validate --scenario collision_home --no-recovery \
  --depth-cloud --seed 174 --output log/wheel-174
python -m docs.following.validate --scenario collision_home --no-recovery \
  --depth-cloud --visual-fusion --seed 174 --output log/visual-174
```

Compare `wheel_impact_error_m` for encoder drift, `impact_error_m` for
EKF position drift during the impact,
`recovered_error_m` for map pose error at Home dispatch and
`home_error_m` for physical distance from the start.

On revision `7c25700`, both profiles passed the matched runs on fresh maps
with seeds 175 and 176.

- Seed 175 impact drift fell from 97.9 to 11.1 cm (89%). Map error at Home
  dispatch was 1.5 cm in both runs. Final Home distance went from 6.8 to 7.8 cm.
- Seed 176 impact drift fell from 99.1 to 17.3 cm (83%). Map error at Home
  dispatch fell from 1.5 to 1.4 cm. Final Home distance fell from 21.2 to 9.5 cm.

Raw wheel drift was 97.7–98.7 cm across the four runs. Map error stayed below
2 cm in the last five seconds before Home. The earlier seed 174 pair had a
17% reduction in impact drift.

Two seed 175 drives interrupted synchronized RGB-D frames for 1.5 seconds
at a time. Valid visual velocity returned within 0.19 s on the straight and
0.13 s during an in-place turn, with at most 30 ms between EKF updates during
each interruption. During pallet slip, the relay restored nominal wheel
covariance after 0.52–0.55 s and downweighted the wheels again when visual
evidence returned. In one drive after straight-line reacquisition, the relay
mistook free travel for slip for 80 ms. The EKF estimate dipped to 0.072 m/s
at a physical speed of 0.129 m/s.

The original runs used 0.06 m/s as the visual speed threshold for detecting a
stop. At the tuned threshold of 0.04 m/s, a regression test preserves wheel
weight for the recorded false detection. In a repeat outage drive, visual
velocity returned after 0.21 s on the straight and 0.11 s in the turn. Wheel
weight stayed nominal on the straight and fell again after camera evidence of
pallet slip returned.

The tuned fusion passed both collision runs. Against the recorded wheel-only
controls, impact drift fell from 97.9 to 38.7 cm on seed 175 and from 99.1 to
17.2 cm on seed 176. Map error at Home dispatch was under 1 cm in both runs.
Final Home distances were 9.2 and 9.6 cm.

All 565 tests passed in ROS Jazzy. Run evidence is in `log/187-validation`.

### Distinguishing timing errors from tracking loss

For [#224](https://github.com/RaulIQ/robocell/issues/224), two headless
`collision_home` runs used revision `940bf10`, ROS Jazzy, Cyclone DDS,
software rendering and seed 175. Run from a sourced workspace with a
fresh output directory.

```bash
python -m docs.following.validate --scenario collision_home --seed 175 \
  --no-recovery --depth-cloud --visual-fusion --output log/vo-175
```

In the first run, an independent observer matched downstream samples
to their inputs by exact timestamp. All 7,676 calibrated IMU samples,
3,940 wheel odometry samples and 526 fused visual velocities matched.
All 785 depth scans reached navigation with their original stamps.
The median wall time between the two scan callbacks was 5.4 ms and the
maximum was 11.5 ms. Five costmap freshness warnings occurred at startup.
No scan expired waiting for TF and the controller reported no costmap
timeout.

In the second run, consecutive `/visual/odometry` stamps were 14.960 s
and 17.816 s. The observer saw 28 navigation scans and recorded 22 RGB-D
pairs between them. To distinguish stages, match each RGB-D stamp to
the image and calibration stamps, check TF from the camera to
`base_footprint` and from there to `odom` at that time, then compare
`/odom_info`, `/visual/odometry` and `/fusion/visual`. A missing report
alone cannot establish tracking loss. Check the `lost` flag explicitly.

Two standalone odometry replays used the recorded images. One kept
the original capture intervals. The other assigned a 100 ms interval
to 190 pairs, supplied the corresponding recorded poses before each
frame and held the simulation clock at each capture time. In the latter
replay, all 190 pairs had matching timestamps, available TF and a tracking
report. Twenty reports indicated lost tracking. Neither replay produced
velocity for any of the 22 images inside the original gap.

### Tracking the pallet retreat

For [#225](https://github.com/RaulIQ/robocell/issues/225), the median
fraction of pixels with valid depth fell from 40.5% in the five frames
immediately before the gap to 18.5% in the 22 frames inside it. The pallet
hid most of the textured floor. Waiting for three registration failures
before resetting left the longest replay gap at 2.5 s.

The odometry node now detects ORB corners at eight scales spaced by a
factor of 1.2. A FAST threshold of 7 admits low-contrast corners. The node
follows corners between frames with optical flow and fits
the motion using depth in both frames. A 3D match must agree within
1.5 cm. The relay still requires at least 20 inliers and applies the same
speed, variance and age limits. The mapping node keeps its own settings.

The replay below used the same 190 pairs and poses at 100 ms intervals.
All pairs produced tracking reports. A valid estimate passed the velocity
checks in `trusted`. The last column counts only the 22 original gap frames.

| Odometry | Lost reports | Valid estimates | Longest valid velocity gap | Median inliers in gap | Valid in gap |
| --- | ---: | ---: | ---: | ---: | ---: |
| Frame to map | 20 | 149 | 2.5 s | 0 | 0 |
| Frame to frame | 2 | 185 | 0.3 s | 92 | 22 |

Another paired replay supplied the same poses and used reliable delivery
to preserve all 190 reports at the original capture intervals (68 to
374 ms). The new settings gave 189 valid velocities after the first
frame initialized tracking.
All 22 frames in the gap passed the velocity checks. The longest interval
between velocities fell from 3.264 s to 0.374 s in this paired replay.

Replay preserves the original displacement between images. To check
fresh views, two short seed 175 drives requested a new render every
100 ms of simulation time. The simulation ran at 0.36 times wall speed
for this comparison only. Some reports were 200 ms apart. Both drives
ended at 21 s, before Home.

| Odometry | Accepted / reports | Longest gap | Median inliers | Peak EKF drift at impact |
| --- | ---: | ---: | ---: | ---: |
| Frame to map | 125 / 169 | 2.9 s | 64 | 7.8 cm |
| Frame to frame | 166 / 166 | 0.2 s | 345 | 9.5 cm |

Run the `collision_home` command above at normal speed to measure the
production profile. With visual fusion enabled, `outcome.json` scores the
first 17.736 s through the turn after retreat. `visual_reports` counts
distinct `/odom_info` stamps. `visual_lost` counts explicit tracking
failures. `visual_coverage` is the fraction of reports with successful
tracking and a matching `/fusion/visual` stamp. `visual_gap_s` includes
gaps at both ends of the interval. `visual_median_inliers` includes failed
registrations. The same metrics prefixed with `retreat_` cover just the
reverse command from 12.118 to 15.118 s. Use `impact_error_m` to compare
the EKF with MuJoCo truth.

In the original seed 175 drive, 3 of 22 retreat reports had matching
velocities. Both full drives with the new settings accepted all 30 retreat
reports and had a maximum retreat gap of 136 ms. The table covers the
whole initial maneuver through the turn. Home distance was measured
at the end of each run.

| Drive | Longest gap | Peak EKF drift at impact | Home distance |
| --- | ---: | ---: | ---: |
| Original recording | 2.856 s | 25.2 cm | 11.2 cm |
| New settings, default Cyclone DDS | 2.278 s | 38.9 cm | 11.0 cm |
| New settings, Cyclone DDS from Compose | 0.374 s | 12.8 cm | 10.8 cm |

The 2.278 s gap occurred before the pallet approach. Three estimates
arrived over 0.9 s late and exceeded the relay's 0.65 s age limit.
These runs show variation in drift at impact even with continuous
tracking on retreat. A separate gap of 1.258 s occurred on the way
Home in the Compose run. Seven consecutive reports contained no
features. The robot still reached Home within the 0.25 m tolerance.

### Visual tracking on the way Home

For [#227](https://github.com/RaulIQ/robocell/issues/227), the same
metrics with the `home_` prefix cover captures from `home_goal` up to
but excluding `home_result`. An unfinished action has no Home scores.
`home_visual_gap_start_s` and `home_visual_gap_end_s` give the longest
gap's boundaries in seconds from scenario start. Within that gap,
`home_visual_gap_reports` counts reports without an accepted velocity
and `home_visual_gap_zero_features` counts those with no features.
The `odom_info` entries in `localization.jsonl` preserve each feature
count, inlier count and tracking status at the simulation capture time.

The original log shows seven featureless reports between 46.600 and
47.858 s. To inspect the images, we recorded a new seed 175 drive with
the Compose settings and replayed 236 RGB-D pairs with registered depth
and their original timestamps. The drive and replay both lost velocity
from 46.260 to 47.892 s. Of 23 reports in that gap, 13 had no features.

During the turn, the camera faced the south wall from about 0.38 m away.
The simulated D415 discards depths below 0.45 m. On ten consecutive
frames, ORB found 127–202 corners per color image but the registered
depth image contained only zeros. As the wall left the view, the first
frame with 44 features initialized tracking. The next frame, 68 ms
later, produced 35 inliers from 40 matches. The relay accepted that
capture immediately with the 20-inlier minimum unchanged. Home finished
11.3 cm from the start, within the 25 cm tolerance.

In a second drive, an independent subscriber confirmed all 199 Home
reports and the 1.564 s gap from 46.504 to 48.068 s. Fourteen of the
22 reports in the gap had no features. The relay accepted the next
estimate with 32 inliers, 68 ms after tracking initialized again.

### Wheel weight at pallet contact

For [#228](https://github.com/RaulIQ/robocell/issues/228), a seed 175
drive with the Compose settings first touched the pallet at 8.36 s.
The relay raised the forward wheel variance from 0.0000071 to 1.0 at
8.70 s. A camera speed of 0.0485 m/s captured at 8.630 s arrived 150 ms
later. The wheels still reported 0.253 m/s. That single frame restored
normal weight for ten wheel samples from 8.78 through 8.96 s. The next
two stops raised the variance again at 8.98 s.

Three paired replays used the same accepted visual velocities and wheel
samples. One EKF received the recorded wheel variances and the other
received the revised values. Only those ten samples differed. Peak
forward displacement error relative to MuJoCo from contact until the
reverse command fell from 19.0 cm to 11.8–12.3 cm. The replay omitted
the IMU and measured displacement along the approach direction.

The first full `collision_home` comparison used the original headless
camera settings with fresh output directories, ROS Jazzy, OSMesa and
seed 175. The default profile left `CYCLONEDDS_URI` unset.
The other used the value in `compose.yaml`.
Each cell lists three peak EKF position errors against MuJoCo in centimetres.

| Cyclone DDS | Before (e4a48c2) | Revised relay |
| --- | --- | --- |
| Default | 15.3, 12.2, 15.8 | 19.8, 14.8, 11.0 |
| Compose | 18.9, 13.8, 18.4 | 16.3, 11.9, 12.9 |

First contact occurred at 8.34–8.40 s. During the push, accepted visual
velocities reached the observer 126–284 ms after capture. In the 12.9 cm
drive, four estimates exceeded 0.04 m/s in magnitude after confirmation.
Wheel variance stayed at 1.0 from 8.72 s until 12.20 s, when the wheels
slowed for the retreat.

An additional Compose drive overlapped the test suite. Three estimates
arrived 0.76–0.97 s late around contact and exceeded the age limit.
The relay kept normal wheel weight from contact at 8.32 s until 10.00 s.
Peak error reached 46.1 cm. The 12.9 cm drive repeated this trial without
the test load. All 13 drives finished within 12.3 cm of Home. These
trials do not establish a DDS effect. Delays before the first two stops
still allow drift to accumulate.

In the separate camera outage test below, the relay restored normal
wheel weight 0.50 s into the 1.5 s interruption at the pallet. It
reduced wheel weight again 0.60 s after the interruption ended.

### Camera delay before slip detection

The original headless drive requested a new image every 34 ms with
shadows and reflections enabled. In a separate 18 s diagnostic drive
on `3a61d4e`, all 16 logical CPUs reported about 544 MHz for two seconds
around contact. The simulator publishes calibration after rendering
each pair. For the frame captured at 8.726 s, the probe received that
message 844 ms after capture. The odometry report arrived
20 ms later. The relay correctly rejected the stale estimate. The first
contact was at 8.34 s, wheel weight fell at 10.28 s and peak EKF error
reached 55.4 cm.

The pallet scenario now uses the same camera settings as the interactive
cube workshop and the corridor scenario. The simulator requests a pair
every 68 ms and skips shadows and reflections. In three short seed 175
drives per profile, the median age of accepted visual velocities over
the initial maneuver fell from 154–168 ms to 72–79 ms. One drive still
had a 2.04 s gap before contact. These short drives ended before Home.

Six full seed 175 drives alternated the two Cyclone DDS profiles on
fresh maps. The table gives peak EKF error against MuJoCo through the
retreat and the final distance to Home, in centimetres.

| Cyclone DDS | Peak EKF error | Home distance |
| --- | --- | --- |
| Default | 7.41, 7.08, 10.35 | 11.22, 11.28, 11.18 |
| Compose | 8.95, 7.08, 8.35 | 9.93, 11.30, 11.17 |

Wheel weight fell 220–300 ms after contact and stayed low until retreat
in all six drives. Median peak error was 7.88 cm, compared with 13.87 cm
for the revised relay with the original camera settings. All six drives
passed the 0.25 m Home check. The third default drive still had a 1.62 s
gap in accepted visual velocities during retreat. The lighter rendering
profile cannot guarantee timely estimates during CPU slowdowns.

### Camera outage regression

Run the headless scenario from the ROS Jazzy workspace with the built overlay
sourced and the same render device as the following suite.

```bash
python -m docs.following.camera_outage --seed 175 --output log/camera-outage
```

The scenario drops synchronized RGB-D frames for 1.5 simulated seconds during
straight travel, an in-place turn and forward wheel slip against a pallet.
It checks for EKF update gaps over 0.12 s and requires an accepted visual
velocity within 0.75 s of the first frame after each outage. Each accepted
visual velocity must carry the timestamp of a forwarded RGB-D frame.
These timestamps must increase in publication order. The wheel relay
must restore nominal weighting during pallet slip while frames are absent,
then reduce wheel weight when visual evidence returns. On the straight and
during the turn, wheel weight must stay nominal after reacquisition.

The validator exits with a failure if any check fails. The output directory
contains the launch command, ROS logs, timestamped samples and `summary.json`.

Two seed 175 runs with the Cyclone DDS configuration from `compose.yaml`
resumed visual velocity within 0.364 s. The longest EKF gap was 0.030 s.
In two runs without `CYCLONEDDS_URI`, one passed and one took 1.424 s to
resume during the turn. That run logged fewer odometry reports than
forwarded frames. Check delivery as well as registration when reproducing
this failure.

## Collision recovery and Home

If Nav2 reports a recoverable Home planning failure, the robot can back up
once per Home request. Nav2 checks the retreat for collisions and sends the
command through the navigation velocity mux. The retreat is limited to 15 cm
at 0.06 m/s before the planner retries.

The `collision_home` scenario maps several viewpoints near the start, turns
toward the pallet and drives into it. On first pallet contact the test calls
`/localization/recover`. It keeps driving long enough for the encoders to
accumulate drift, reverses and turns back toward the mapped area. The robot
surveys that sector again and drives away from the start before requesting
Home. The controller receives RGB-D and odometry. MuJoCo supplies the contact
event to the test and the reference position for scoring.

Recovery loads the whole graph. RTAB-Map uses the depth cloud to register
surfaces at different heights and processes up to four observations per
second. The localization profile discards cached odometry constraints after
impact. For an explicit request, the node waits for the wheels to stop or
reverse before counting fresh map observations. Two consistent corrections
referencing different map nodes release Home once RTAB-Map acknowledges the switch back to mapping. A visual loop
closure requires at least 17 inliers.
The experimental recovery profile disables ICP refinement of neighboring
nodes so its wider search limits apply to matching against the map.

When mapping resumes with a depth cloud, RTAB-Map waits for a loop closure
to the existing map before adding a new graph segment. This preserves the
correction for wheel slip while the robot revisits known places. The recovery
profile extracts multiscale ORB features from both frames, including stored
frames from older maps. As in visual odometry, each inlier must agree in
3D within 0.015 m before ICP refines the alignment.

Each `match` in `localization.jsonl` records its recovery decision, current
`map_to_odom` correction and latest `map_error`; recovery transitions carry the
same evidence. The recovery node also writes structured JSON events for its
trigger, candidates, corrections, mode changes and timeout to `launch.log`.

```bash
python -m docs.following.validate \
  --scenario collision_home --seed 174 --output log/collision-home
```

The run requires a recovery trigger at or after the first named pallet contact.
The `trigger_delay_s` metric is the time between the two notifications on the
scenario clock. A negative value fails the run. The scenario also requires at
least 0.30 m of measured drift after impact, a corrected map-pose error within
0.25 m before Home, a net increase in free cells after recovery and a final
ground-truth position within 0.25 m of the start.
The robot must also begin Home outside the 0.25 m arrival radius, and Nav2
must report success while the robot is physically within that radius.
The largest sampled position error between release and the Home request
must also stay within 0.25 m.

Three fresh maps with seeds 174, 175 and 176 passed. Uncorrected odometry
drifted by 0.98 m in all three collisions. The largest position errors
between release and Home were 4.6, 3.1 and 0.9 cm respectively. Nav2
started each return 0.53 m from home and succeeded. The final physical
distances from the start were 8.8, 8.2 and 7.8 cm.

To repeat the collision fixture with four visual and geometric landmarks, add
`--landmarks`. Keep the same seed and use separate output directories for the
baseline and experiment:

```bash
python -m docs.following.validate \
  --scenario collision_home --seed 174 --output log/collision-home-base
python -m docs.following.validate \
  --scenario collision_home --seed 174 --landmarks \
  --output log/collision-home-landmarks
```

Compare accepted matches, recovery transitions and `map_error` in the two
`localization.jsonl` files. The landmarks are disabled by default.
To isolate database reuse and recovery, pass `--database /ws/log/<copy>.db`
and optionally `--no-recovery`. Include `--depth-cloud` for a database built
with cloud registration. Existing databases default to planar scans.
RTAB-Map modifies the selected database, so use
a copy for each experiment and keep a separate output directory.

## Continuous mapping after impact

Run the same collision trajectory without the recovery service or mode changes:

```bash
python -m docs.following.validate \
  --scenario collision_home --no-recovery --depth-cloud \
  --seed 174 --output log/mapping-drift-174
```

Fresh SLAM databases select depth clouds automatically. The mapping profile
combines visual matching with ICP (`Reg/Strategy=2`), processes observations at
4 Hz, requires 17 visual inliers and uses point-to-plane cloud registration.
During registration, ICP pairs points at most 0.05 m apart to reduce false
translation during turns in place. The maximum correction is 1.0 m in
translation and 0.15 rad in rotation. Localization and explicit recovery
keep point-to-point registration with a 0.2 m correspondence distance.
Planar mapping uses a 0.1 m correspondence distance.

Cloud mapping rejects a loop closure if the largest normalized graph error
exceeds 2.0. In a recorded `home_return` run, RTAB-Map matched two places
after Nav2 had reported success. The error ratio was 2.89. Replaying all
175 frames with the tighter limit rejected that match and reduced the final
`map` to `odom` translation from 0.778 m to 0.009 m. On a separate
`collision_home` recording, the same limit preserved the 0.96 m correction
needed after wheel slip. These translations measure corrections to odometry.
Use `peak_map_error_m` to compare the live estimate with the simulator pose.

The [RTAB-Map parameter definitions](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h)
describe these settings; the [Kinect mapping example](https://github.com/introlab/rtabmap/wiki/Kinect-mapping)
demonstrates loop closures while constructing a map.

The run requires at least 0.30 m of wheel drift, an accepted map match between
impact and Home, map-pose error at Home below 0.25 m, and new free cells after
that corrected pose. Nav2 must succeed with a physical Home error below 0.25 m.
Any recovery activation fails this mode. Contact and ground truth are used
only for scoring; the trajectory and Home request are scripted.
Home is requested at 36 seconds, so this test proves correction and subsequent
navigation, not an automatic decision about when localization is trustworthy.

With point-to-plane registration and seed 174, wheel drift reached 96.5 cm.
The map pose had a peak error of 27.6 cm during the run and an error of
2.5 mm before Home. The robot finished 11.2 cm from its start. The map
gained 556 free cells after the corrected pose.

Earlier point-to-point runs with seeds 174, 175 and 176 passed without
recovery activations.
Wheel drift reached 98.1, 98.1 and 98.4 cm; map-pose errors before Home were
0.36, 0.37 and 0.28 cm. Final physical Home errors were 8.15, 9.18 and 8.35 cm.
The maps gained another 452, 505 and 477 free cells after the corrected Home
pose. Evidence is under `log/185-mapping-drift/mapping-<seed>/collision_home`.
The ordinary `map_expansion` scenario also passed, gaining 775 free cells
without contacts. All 557 Python tests passed in the ROS Jazzy container.

The same impact fixture failed with the original profile, with visual matching
alone, and with visual matching plus 4 Hz processing. Their map-pose errors
before Home were 90, 80 and 50 cm respectively. These comparisons support
using the complete cloud profile for this scene; three seeds do not establish
reliability in other environments.

On the saved manual run, wheel drift shifted the visual search window and
RTAB-Map repeatedly rejected loop closures. Cloud mapping now searches for
visual correspondences across the image when odometry supplies a guess.
On RTAB-Map 0.23.14, one live run aborted while looking up a missing
loop link for statistics (Rtabmap.cpp:4290). The last committed frame
was 764. Cloud mapping now checks one proximity path per observation
and disables automatic deletion of graph links during optimization.
Home retains its 0.1 m planner tolerance.

To replay the manual drive with the recorded frames and wheel odometry, run
the following in the ROS container using a fresh output filename:

```bash
rtabmap-reprocess -g2 -db --Vis/CorGuessWinSize 0 \
  --RGBD/OptimizeMaxErrorRepairRadius 0 --RGBD/ProximityMaxPaths 1 \
  log/rtabmap.1CzqSF.db log/manual-repaired.db
```

All 1,736 frames yielded a final position of (1.06, -2.65) m in one replay.
The final simulator position, expressed in the map frame using the initial
robot pose, was (1.09, -2.59) m. Nav2 found a path from the corrected pose
to (0, 0) on the reconstructed occupancy grid.
With the current settings and the Compose render device, seed 174 accumulated
0.99 m of wheel drift at the pallet. RTAB-Map accepted 51 matches before Home
and reduced the position error to 1.1 cm. Nav2 returned within 8.7 cm of the
start. Two runs using software rendering missed the acceptance limits while
scan updates were delayed.

In an earlier MuJoCo return test with graph repair enabled, the robot started
at the measured final world position with the heading estimated by the replay. The test fixed the
initial map-to-odom transform from the reconstructed pose and used the saved
grid, live depth scans and the production Home behavior tree. Nav2 succeeded
8.8 cm from the original physical start. Fresh continuous mapping runs with
seeds 174–176 also returned Home when run sequentially. Concurrent runs
had sensor and costmap timeouts and did not all complete.

## Control loop profiling

The [control loop profile](control.md) measures RGB-to-command latency, target visibility, horizontal centering error and CPU use during motion and occlusion.

## Interactive frame pacing

Run this from the repository root with the display available. Use a fresh
output directory for each run. Append `--no-rviz` to the validator command
to repeat with only the MuJoCo window.

```bash
docker compose run --rm dev bash -ec '
  source /opt/ros/jazzy/setup.bash
  python -m colcon build --symlink-install --packages-up-to robocell_sim
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:${PYTHONPATH:-}"
  python -m docs.following.validate --scenario frame_pacing --seed 198 \
    --visual-fusion --show --output log/pacing-gui
'
```

The cube starts at stand-off, moves from seconds 8–16, and then stops.
`frame_pacing/pacing.csv` records monotonic receipt times and simulation stamps.
The camera event is the calibration message published after each rendered
RGB-D pair. It measures camera delivery. Display presentation time is outside
this measurement. The report counts distinct Nav2 controller goal IDs.
`frame_pacing/outcome.json` includes p99 and maximum gaps for each phase and
the whole run. CPU load is mean cores used by the container. GPU load is the
sampled device-wide busy percentage when the kernel exports that counter.

The regression verifies native RGB (1920 × 1080) and depth (1280 × 720)
using both camera calibration messages. It allows p99 gaps up to 100 ms for the clock and 200 ms for the
camera, and a maximum gap of 250 ms for either. It requires at least 90% of
visual odometry reports to retain tracking, at most two goals during the
six-second initial stand-off, and at least 0.5 m of travel after the cube moves.

On a Ryzen 7 H 255 with Radeon 780M, the following wall-time gaps cover the
entire 26-second scenario with seed 198. The original run used `c6bc813`.
The 640 × 360 runs document the earlier reduced-resolution profile.

| Build and view | Clock p99 / max, ms | Camera p99 / max, ms | Initial stand-off goals |
| --- | ---: | ---: | ---: |
| Original, with RViz | 95 / 290 | 373 / 431 | 241 |
| 640 × 360, with RViz | 15 / 46 | 73 / 75 | 0 |
| Original, without RViz | 133 / 212 | 345 / 383 | 264 |
| 640 × 360, without RViz | 15 / 43 | 73 / 77 | 0 |

With RViz, mean CPU load during the initial stand-off fell from 8.6 to 3.3
cores and mean GPU load from 55% to 44%. The robot advanced 0.79 m in the reduced-resolution run,
with a median settled distance of 1.17 m from the cube.

At native resolution with RViz, the 8.3 Hz profile measured 19 / 47 ms
(p99 / maximum) for the clock and 126 / 135 ms for camera delivery. Nav2
received zero goals during initial stand-off. Visual odometry retained
tracking in 99.5% of reports and the robot moved 0.80 m after the cube moved.
With only MuJoCo open, the clock measured 16 / 46 ms and camera delivery
measured 125 / 136 ms.
At 10 Hz with native resolution, camera delivery gaps reached 725 ms on the
same machine.

At 14.7 Hz and native resolution with RViz, two Power Saver runs measured
camera delivery gaps of 107 / 135 ms and 124 / 157 ms (p99 / maximum). Visual
odometry retained tracking in every report, and the robot moved 0.80 m in
each run. With the Balanced profile, the maximum camera gap reached 667 ms
as all logical CPUs periodically dropped to about 544 MHz. The power profile
is a host setting.

## Reproduce

Build the development image and run the suite from the repository root:

```bash
docker compose build dev
docker run --rm \
  -v "$PWD:/ws" \
  --user ubuntu \
  --device /dev/dri:/dev/dri \
  --group-add "$(getent group render | cut -d: -f3)" \
  -e MUJOCO_GL=egl \
  robocell-dev \
  bash -c '
    source /opt/ros/jazzy/setup.bash &&
    python -m colcon build --symlink-install --packages-up-to robocell_sim &&
    source install/setup.bash &&
    export PYTHONPATH=/ws:/ws/src/robocell_sim:$PYTHONPATH &&
    python -m docs.following.validate --seed 174 --output log/follow-174-ros
  '
```

Select one scenario and a
fresh output directory with:

```bash
python -m docs.following.validate \
  --scenario loss_recovery --seed 174 --output log/follow-174-loss
```

Add `--slam` to build a global map with D415 while preserving rolling-costmap
navigation. Add `--show` to run that scenario with the MuJoCo viewer and RViz. The
report is written to `report.md`, `summary.json`, scenario CSV files and
PNG plots in the selected output directory. Existing output directories
are refused.

The unit and report tests run with:

```bash
python -m pytest -q src docs
```

## Limitations

One seed per scenario does not provide a statistical completion rate or a
claim about other speeds and geometries. The D415 has a narrow field of
view: obstacles outside it cannot affect navigation until observed, and
occlusion can hide both the target and a hazard. Simulated depth is
geometric, without stereo matching errors, distortion or rolling shutter.
The raised target and moving mocap obstacle are scenario fixtures, not a
person-following demonstration.
