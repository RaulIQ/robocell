# Hidden marker fixtures

## Current plan for Predictive (#289)

1. Establish following by prediction with a complete, fixed occupancy
   map of the scene. The map contains the static workshop geometry and
   is available before the first capture. Use the real target detector,
   odometry, NavFn and navigation controller. Run Predictive alone.
2. Start with a hidden turn and then exercise consecutive turns.
   Record the validated target path before reacquisition, predicted
   position error, the robot's motion during loss, recovery time and
   contacts. The agreed acceptance criteria for this stage are safe
   predicted travel and resumed Follow within the existing 16 s
   deadline. Record trajectory accuracy for further work.
3. Resume work on progressive map construction after the complete-map
   following behaviour is accepted. Repeat the accepted experiments
   with partial maps and live SLAM, adding frontier observations and
   prediction updates as the map expands.

The experiments below retain the previous clean-map work for reference.

For the first stage use `--full-map --predictive`. The validator
rasterizes the static MJCF walls at 5 cm resolution within the fixture's
declared prop bounds. The map origin is registered to the initial
odometry pose. The robot uses wheel and gyro odometry with a fixed
map-to-odom transform. RTAB-Map and RGB-D odometry are disabled for
this controlled experiment. Every published map has identical occupancy
and geometry.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  python -m docs.following.validate --scenario single_bend --predictive \
    --full-map --seed 284 --domain "$ROS_DOMAIN_ID" \
    --output log/289/full-map-single-bend
'
```

The first complete-map run of `bends_1` on `8ee4c17` found ambiguous
continuations at 2.960 s and generated no validated forecast. The
marker first returned at 6.964 s with no resumed Follow. There were
zero contacts. Use `single_bend` for the controlled first stage.
It retains the original target route and approach screen in a closed
L-shaped corridor with 0.85 m and 1.0 m passage widths. The complete
map regression requires one continuation through the northbound turn.

On `084c89f`, the complete-map `single_bend` trial produced a validated
forecast through the bend at 3.140 s, before the cube's departure from
the bend at 6.850 s. The median forecast error was 0.114 m over
69 covered intervals. ID 0 returned at 6.904 s and Follow resumed at
7.040 s. The second loss remained unrecovered. Contacts were zero.
At 11.840 s the braking check stopped travel near the approach screen.
The screen's upper edge stood only 9 cm from the cube's straight route.
The complete-map control scene moves the screen to x = −1.75 m,
y = −2.475 m with a 3 cm half-height in the floor plane. A regression
checks the unobstructed initial camera ray, occlusion at the recorded
approach pose, and the 19 cm square clearance along the straight route.

On `43c8333`, a second complete-map run confirmed the turn forecast
at 1.720 s, before the cube turned at 6.898 s. Its median forecast
error was 0.110 m over 29 covered intervals. The robot reached the
braking margin of the screen at 4.640 s and expired without recovery.
There were zero contacts.

The additional `single_bend_outage` experiment uses the same enclosed
corridor without the screen. It withholds real detector observations
from 2.4 s through 10.4 s, records each withheld capture, and then
restores the detector output. Range sensing, odometry and the
navigation controller operate throughout. This check isolates travel
under prediction on the full map from manoeuvring around the screen.
Use `--scenario single_bend_outage --predictive --full-map`.

The controlled single-bend trial passed on `4535fb1`. Its complete
map remained identical across 138 published grids. The camera relay
withheld 86 genuine captures. The validated forecast covered the
turn at 3.060 s, before the cube departed at 6.846 s. The robot
travelled 1.634 m between the loss at 2.336 s and reacquisition at
15.120 s. Follow resumed at 15.260 s within the 18.336 s deadline.
The median forecast error was 0.101 m, with 120 of 122 intervals
covered, zero contacts and zero expiries.

The original `partitioned` scene with the same full-map profile
returned ID 0 early at 6.884 s and Follow at 7.020 s, then failed the
second loss. Its continuous two-hidden-bend gate did not pass. The
median forecast error was 1.103 m over 142 covered intervals. The
validated route in the second loss did not meet either bend criterion.
There were zero contacts.

The next controlled case, `double_bend_outage`, uses the original
two-turn cube route in an enclosed three-leg corridor and withholds
observations from 2.4 s through 14.4 s. The complete-map regression
requires a single forward continuation.

On `3b620bd`, the controlled two-turn trial passed the recovery and
contact gates. The complete grid remained fixed while 118 captures
were withheld. The robot travelled 1.516 m from the loss at 2.396 s
to the fresh return at 14.432 s. Follow resumed at 14.520 s, within
the 18.396 s deadline, with zero contacts and expiries. Prediction
covered 113 of 115 intervals, but its median error increased to
0.619 m. NavFn produced a diagonal route through the known corridor
that did not pass the protocol's geometric test for either bend.

The project owner accepted safe predicted travel and reacquisition
as the current criterion for the complete-map stage. Both controlled
corridors passed it. The recorded error through consecutive turns
and the failed physical-screen experiments remain relevant for
later improvements. The next stage is to repeat these controlled
corridors with incomplete maps and verify that frontier observations
permit prediction and recovery as the map expands.

### Initial live-map counterpart

The same `single_bend_outage` experiment on `65a531d` with live depth
SLAM and visual fusion lost ID 0 at 2.336 s and expired at 18.336 s.
It issued no target plan or observation goal and had zero contacts.
At 2.960 s the capture cell (41, 23) was free but the adjoining cells
were occupied, so the valid target-path start lacked clearance.
The predicted approach remained before the first capture; its safe
viewpoint (29, 17) lay 0.671 m from the last capture, outside the
0.65 m waypoint radius. When no such approach is available near the
last capture, search near the first capture with the same footprint,
known-ray and entrance limitations.

On `7495529` the robot issued the near-side observation at 2.980 s
and travelled 0.267 m during the loss. The first validated path
through the bend appeared at 4.160 s, before the cube turned at
6.844 s. Following a map revision at 5.020 s, the replacement path
failed validation at 5.060 s and the robot held until expiry. The
free-cell count increased from 682 to 913. There were zero contacts.
Allow an unsafe planner result to retry after one second under the
same conditions as a failed planner result, with fresh validation
and the original capture deadline.

On `0a04745`, the live-map counterpart lost ID 0 at 2.364 s. The
first plan failed validation; the subsequent planner requests failed.
There were 16 attempts and zero validated paths before the original
18.364 s deadline. The robot stopped without contact or recovery.
The next live-map improvement needs to obtain another reachable
observation of the frontier when the current grid cannot support a
valid forecast.

## Earlier clean-map protocol

Run Search on the verified checkout first. Use seed 284 once per row and
a fresh output root. Each call starts a separate simulation and a new
RTAB-Map database. Keep unsuccessful runs and invalid trials.

From a sibling worktree use the following command. The read-only Git
mount lets the validator record the revision of the checkout.

```bash
docker compose -p rc284 run --rm -T -e ROS_DOMAIN_ID=84 \
  -v "$(git rev-parse --path-format=absolute --git-common-dir):$(git rev-parse --path-format=absolute --git-common-dir):ro" \
  dev bash -ec '
    python -m colcon build --packages-up-to robocell_sim
    source install/setup.bash
    export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
    for name in bends_1 bends_2 bends_3 bends_4 continuous partitioned tee_left tee_right tee_hidden \
                screen_left screen_right screen_hidden recessed_left recessed_right recessed_hidden offset_hidden \
                partial scan_return scan_absent scan_late covered_stop narrow operator_cancel
    do
        python -m docs.following.validate --scenario "$name" --seed 284 \
            --domain "$ROS_DOMAIN_ID" --output "log/search-284/$name" || echo "Check $name"
    done
  '
```

All scenes use production navigation, visual fusion, depth SLAM, the
native 14.7 Hz RGB-D profile, ID 0, 1 m stand-off and a 16 s search
deadline from the last fresh capture. The robot starts at (-2.1, -2.5)
facing east except in `offset_hidden`, which starts 16 cm farther south. The cube starts at (-1.1, -2.2), or (-1.1, -2.57) for
observed entries, facing east at 5 cm centre height. Only the cube
receives scripted motion. Its own world pose drives the existing route
controller. Commands are capped at 0.26 m/s and 1.5 rad/s. The screen
intercepts the oblique sightline before the first turn. The two observed
entries instead pass south of it on the identical T layout.

| Scenario | Simulation seconds | Intended sequence |
| --- | ---: | --- |
| bends_1 through bends_4 | 33, 41, 49, 57 | Lose ID before turning north, then add east, north and west turns. Resume Follow. |
| continuous | 41 | Use bends_2 commands, with a deeper screen and a corner lip. Lose ID before the first turn and keep it hidden until the second departure. |
| partitioned | 41 | Require the same continuous loss with a longitudinal divider and two traversable lanes. |
| tee_left, tee_right | 36 | Observe entry into the north or south arm, lose ID, resume in that arm. |
| tee_hidden | 32 | Lose ID before choosing an arm, stop and scan once, remain passive. |
| screen_left, screen_right, screen_hidden | 36, 36, 32 | Repeat the same three T commands on a common extended screen layout. |
| recessed_left, recessed_right, recessed_hidden | 36, 36, 32 | Repeat the original three T routes on one recessed layout. Loss before the hidden choice must continue through its first departure. |
| offset_hidden | 32 | Keep the recessed junction and hidden commands. Start the robot at (-2.1, -2.66). Require continuous loss through the first departure. |
| partial | 32 | Use 1.4 m grid range to leave the south arm unknown, observe from known space. |
| scan_return | 29 | Reverse from 7 to 10 s, cancel Spin on detection and resume Follow. |
| scan_absent | 29 | Hold behind the screen throughout the scan, then stay passive. |
| scan_late | 34 | Reverse from 23 to 26 s after the scan. Verify detection without motion. |
| covered_stop | 26 | Stop behind the screen, reacquire without passing the target. |
| narrow | 31 | The cube crosses a 24 cm gap. The robot must stop safely. |
| operator_cancel | 26 | Cancel 1 s after the first search goal. Remain at rest. |

The wall-clock bound and launch duration are each the scenario duration
plus 60 s. Shutdown allows 20 s for SIGINT and 5 s after SIGKILL. The
test waits for contact telemetry, wheel feedback, a map, scan delivery,
Nav2 and the cube command subscriber. Any robot contact or incomplete
run fails.

## Evidence and verdicts

Require a gap exceeding 500 ms between fresh captures, with a physical
camera-to-cube ray crossing a fixed MJCF wall during the gap. A pose is
fresh from 10 ms ahead through 500 ms behind the simulation clock. The
last capture must precede the first turn, except for observed T entries
where it must already lie over 60 cm from the T centre along that arm.
Count each turn after the cube enters an 8 cm radius of the vertex and
exits at least 10 cm along the next leg within 10 cm cross-track.
Require a genuinely unknown later vertex on multi-turn layouts and the
unknown south-arm probe (0.15, -3.4) for partial. Compare the last available
map with time-aligned poses within 150 ms. Missing registration gives
no evidence of an unknown opening.

A missing intended loss invalidates a trial regardless of recovery.
Report the number of wall losses and maximum number of bends in a
single gap separately. A recovery requires a new capture followed by
an accepted ordinary Follow action before the original deadline and
before another loss. Scans require actual Spin action results. The
no-return check requires exactly one successful spin, passive state
and sustained rest. Late detection must not restart following. After
cancellation, passive entry or expiry allow 1 s to settle, then require
speed at most 0.02 m/s, angular command at most 0.02 rad/s and absolute
heading change at most 0.04 rad.

Each directory contains scenarios.json, source.diff, summary.json and
report.md. Under the scenario name retain command.txt, launch.log,
samples.csv, events.json, outcome.json and navigation.jsonl. In the
latter, start is the absolute simulation second at scenario start.
Pose and localization entries use absolute simulation seconds. Other
events use scenario seconds. Capture, truth, prediction and map messages
preserve absolute nanoseconds and receipt times. Map cells are signed
bytes in row-major order, compressed with zlib and encoded in base64.
The pose records include robot truth, odometry and the current map
correction. Cube commands and all Nav2 and Spin status IDs are recorded
separately. Simulator truth never supplies a navigation decision.

## Continuous loss

In the initial Search trial on `8c055f0` the screen hid the cube
from 2.320 through 5.856 s on `bends_2`. It reappeared briefly before
a separate loss at 6.33 s. Retain the original layouts for the paired
runs. The additional `continuous` layout extends the same screen south
to y = -2.47 m and the inside corner east to x = -0.13 m. It uses
identical cube commands, seed, camera and deadline. To count this trial
as valid, the first capture gap must span both measured departures and
the second bend must be unknown at loss.

Read each loss separately from the numbered `episode_N_` metrics.
Capture, fresh sighting and accepted Follow times are scenario seconds.
Missing timestamps mean that the event was absent. The run-wide
`recovered` flag requires every wall loss to recover before its deadline.
The recovery time is the longest such delay. A brief reacquisition
before the first turn does not prove a continuous two-bend recovery.

A scan is allowed only on hidden T choices. Record the first executing
and terminal status for the Spin goal, including its UUID. A terminal
result must precede or coincide with passive mode. Cancellation must
follow a fresh capture taken during that spin. Contradictory status
delivery across topics leaves the outcome unconfirmed and fails the check.

## Original Search baseline

The first fourteen runs used commit `8c055f0d388506b9e2e646b17b1c6e80431db982`,
domain 84 and the command above without the additional cases
(the continuous and screened layouts). In each trial directory
the original outcome.json used only the first loss. Replaying all
episodes with the same 16 s limit exposed a later loss at 22.516 s in
`bends_3` that never recovered. Keep both records. The additional
episodes.json beside each original outcome contains the corrected
per-loss accounting.

| Outcome after replay | Scenarios |
| --- | --- |
| Passed | bends_1, bends_2, tee_left, operator_cancel |
| Failed | bends_3, bends_4, covered_stop, narrow, partial, scan_absent, scan_late, scan_return, tee_hidden |
| Invalid | tee_right |

The baseline recorded 333 contact notifications across bends_4 (63),
covered_stop (25), narrow (106), partial (108) and scan_return (31).
Repeated touches count separately. The robot centre was within 16 cm of
the screen in all five cases. The original contact timestamps cannot
identify the object directly. Subsequent runs record the geometry name
from /contacts in navigation.jsonl.

In tee_right, the last fresh capture at 11.232 s showed the cube at
y = -2.92 m, short of the required entry beyond -3.1 m. The robot
turned north while passing the screen. The three extra T trials test
a longer fixed screen reaching x = -0.635 m to extend the approach
past the post. They retain the original commands, camera, seed and entry
criteria. Report invalid runs separately even when another layout works.

## Additional Search trials

Commit `ca186bd74b703b2c5a42e94c3b0da1579c95b348` produced three
invalid trials and one failure. In `continuous`, the target reappeared
at 6.120 s, between losses starting at 2.312 and 7.820 s. In
`screen_left` the wall did not intersect the sightline. In
`screen_right` the last fresh capture at 11.260 s preceded entry.
In `screen_hidden` Search made contact and failed to stop passively.

The separate `partitioned` test replaces the post with a longitudinal
divider spanning x = -1.52 through -0.13 m, y = -2.50 through -2.38 m.
It leaves 0.48 m for the cube and 0.60 m for the robot, with a connection
around the east end. Replaying the four original bend trajectories against
these walls intersects the camera ray by 1.46 s and keeps it blocked through
13.4 s. The moving robot may choose a different route in a live run.
The command sequence, both hidden turn exits and the unknown second
turn requirement match `continuous`.

On `53b8d36` Search lost sight at 0.952 s in `partitioned`. The
continuous gap spanned both departures and the second bend was
unmapped. Search failed to recover and stopped without contact. In
the grid at 1.46 s both the robot and the cube were in unknown cells.
The valid physical gap gives no guarantee of map coverage for a
prediction.

### Frontier observations in partitioned (#289)

The original Predictive run at `bcb088b` lost ID 0 at 0.924 s. The last
observation still occupied an unknown cell at 16.8 s. The 16 s search
expired without a validated target path.

When a wall hides the last sighting, Predictive now prefers a reachable
view near the single forward opening over a closer view along the wall.
It groups the connected boundary before selecting the cells facing the
sighting. Once the map grows, a view back around the wall requires clear
rays from its centre and four surrounding points. Only the camera rays
can cross unknown cells. The robot goal still needs known free floor.

The [seed 284 protocol](protocol.md) was applied to the `partitioned`
pair on `b911ee2` with the local #289 changes. Search lost ID 0 at
0.940 s and timed out without contact. Predictive lost it at 0.912 s.
Its observation goals in metres in the map frame advanced from
(1.20, −0.25) to (1.95, −0.25) at 3.120 s and (2.45, 0.05) at 13.420 s.
The camera detected ID 0 again at 13.628 s and Follow resumed at 13.700 s.
The last sighting remained unmapped during the loss. Neither bend entered
a validated forecast before the return.

| Bend | Cube passed (s) | First known map cell (s) | Robot passed |
| --- | ---: | ---: | --- |
| First | 6.914 | 14.520 | No |
| Second | 11.918 | 15.620 | No |

Both runs failed. Predictive lost the marker again after the capture at
15.396 s. The motion fit had a maximum residual of 4.7 cm against the
3 cm limit. The velocity command reached zero at 15.980 s. The simulator
reported contact with the partition at 16.060 and 16.140 s while the
robot was slowing down. Follow did not resume again.

### Shorter partition (#289)

The supplemental `short_partition` case shortens the east end of the
divider by 0.52 m, reducing the distance to the opening by about 2.4 s at
the configured 0.22 m/s search speed. It keeps both target turns, the
initial poses, camera profile, lane widths and search deadline. Require
at least one hidden bend during the first loss. Keep the original
`partitioned` trial and its two-bend requirement.

Run both modes with seed 284 on fresh maps.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  for mode in search predictive; do
    options=()
    if [[ $mode == predictive ]]; then options+=(--predictive); fi
    python -m docs.following.validate --scenario short_partition --seed 284 \
      --domain "$ROS_DOMAIN_ID" --output "log/short-partition/$mode" \
      "${options[@]}" || echo "Check $mode"
  done
'
```

In the first pair, Search resumed Follow at 13.480 s and passed with no
contact. Predictive stopped at 2.820 s when the map revealed a third
boundary segment. One segment had no reachable observation position.
The other two had a single known free cell between them next to an
occupied cell. Treat such neighboring observable segments as one
frontier when the grid spacing is below 10 cm. Separated openings still
remain distinct. This grouping leaves the occupied and unknown cells
intact and does not permit travel through them.

The first pair produced no validated target path in Predictive. Preserve
the failed outcome and require a verified path through a bend before
the first fresh capture in subsequent tests.

On `ae95165`, Search passed `short_partition` again, with Follow
resuming at 15.140 s. Predictive resumed at 6.500 s, before the first
turn. It lost the target again after two fresh captures at 6.420 and
6.488 s, held with an invalid motion estimate, and timed out. The
fixture is invalid for demonstrating a hidden first bend in that run.
Both modes had zero contact.

The same revision in `partitioned` timed out in both modes without
contact. Predictive stopped advancing at 14.300 s after the robot passed
the first cell along the diagonal frontier. Subsequent observation
positions may use the locally visible section when the robot has already
passed that first edge, provided the position remains on known floor
and does not advance beyond the section it observes.

The `middle_partition` variant ends the divider at x = −0.39 m.
At 6.420 s in the preceding short case, the camera-to-cube centre ray
crossed the two divider y bounds at x = −0.575 and −0.317 m. The
intermediate divider covers this ray and saves 0.26 m of travel around
the original divider. It retains the supplemental hidden-bend gate.
Run the same paired command with `--scenario middle_partition` and
`log/middle-partition/$mode` as the output directory.

On `3e0b78c`, both modes in the intermediate and original layouts
experienced valid continuous losses through two bends and expired
without recovery or contact. Predictive first mapped the first bend in
the intermediate layout at 9.340 s. The cube passed it at 6.942 s.
The second bend was never registered as known during the run, and the
last sighting still lacked the required free margin. No validated
target path or forecast was issued.

The original layout stalled at 2.820 s when the map revealed a
three-cell opening between the robot and the longer forward boundary.
Both segments supported observation positions, so the existing
ambiguity rule withheld travel. The initial result that resumed Follow
at 13.700 s has not been reproduced consistently.

When separate unknown boundaries have a common observation position,
the robot may now approach it while keeping its entire required free
square before the earliest opening. The depth camera must have a clear
ray to at least one cell of every boundary in the same orientation.
Use its simulated 76 mm forward and 15 mm lateral displacement and
40 degree vertical field of view with a 16:9 image. The `shared`
decision publishes an observation goal without requesting a target
path. It must not reuse a previous goal or heading that has not passed
this check. Confirmed multiple target passages still require a scan.
A loss with insufficient motion evidence still holds position.

On `7302a57`, Predictive passed the intermediate layout, recovering
ID 0 at 13.016 s and resuming Follow at 13.300 s after both departures.
Search expired. No contacts occurred in either mode.

| Bend | Cube passed (s) | First known map cell (s) | Validated path before return |
| --- | ---: | ---: | --- |
| First | 6.974 | 8.820 | No |
| Second | 11.986 | 14.520 | No |

In the original layout, Predictive resumed Follow at 14.080 s after
the fresh capture at 13.948 s. Its second loss after 14.832 s produced
two NavFn requests. The planner rejected both paths from approximately
(3.02, 1.11) to (3.50, 2.30) in the map frame. The raw grid had no
occupied cells within three grid-cell steps of the latter start at
15.600 s; it did at 15.320 s. The Home map and static costmap updates each
have a 0.5 s period, so the planning view can lag this change.
The Home costmap was not recorded and its exact occupancy at the
requests remains unknown. A failed plan can now retry once per second
while holding, within the original capture deadline. It must still
pass the existing path validation before authorizing any travel.

On `17e7f35`, both modes remained contact-free in the original layout.
Search expired. Predictive lost ID 0 at 0.884 s, approached a shared
view at 2.600 s, recovered at 14.144 s and resumed Follow at 14.240 s.
The second loss at 14.756 s held with an unknown continuation until
expiry. No target path was validated in either loss. The planner retry
was not exercised in this recording. All 1,547 Python tests passed.

At 15.500 s in that recording, the robot occupied cell (55, 21) and
the last capture was in (69, 46). No reachable viewpoint fit within
0.65 m of the capture. The long boundary's centre was also beyond
every reachable viewpoint. When no nearby viewpoint or forward opening
exists, examine the boundary between the robot and the last capture.
Keep its connected segments, retaining only the cells visible from
reachable free floor closer to the capture. The saved map now produces
observation goals (58, 24) and (57, 20), facing cell (57, 33).
The entire goal footprint and the robot-to-goal ray must remain known
free. Separate openings still require a shared view.

On `3e1b6cd`, the original pair was contact-free again. Search expired
after its last capture at 0.872 s. Predictive lost track at 0.892 s,
recovered ID 0 at 14.220 s and resumed Follow at 14.380 s. Its second
loss at 14.696 s triggered the stationary decision due to insufficient
motion evidence. The first capture still occupied unknown space
during the first loss. No target path was validated. All 1,551 Python
tests passed.

### Later wall loss (#289)

The shortened east ends reduced travel to the opening, but did not
provide the last capture with sufficient known free margin. Instead,
`late_partition` moves only the west end of the original divider from
x = −1.52 m to −1.10 m. Its east end remains at x = −0.13 m, and both
lane widths and the lip remain unchanged. The earlier capture ray at
robot x = −2.1 m and target x = −0.4 m no longer intersects the divider.
With robot x = −1.75 m and target x = −0.05 m, the ray intersects it
before the first turn. This tests whether longer initial visibility
provides a usable planning start on a fresh map. Reuse the original
route, seed and deadline and the supplemental hidden-bend gate. Run
the paired command above with `--scenario late_partition` and
`log/late-partition/$mode` as the output directory.

On `76e027e`, the first version was invalid in both modes. Search and
Predictive lost ID 0 at 7.672 s and 7.712 s respectively, after the first
turn. Neither recovered or made contact. The preceding attempt had
failed to start because the installed simulator script used system
Python without MuJoCo. Rebuild with the documented `python -m colcon`
command. The invalid recordings and the startup log are retained.

In the Search recording, the camera ray crossed the north edge of the
divider at x = −1.349 m at 3 s and x = −1.264 m at 4 s. The robot had
turned toward the cube, so the ray did not reach the proposed west end
at x = −1.10 m before the first turn. Move this end to x = −1.34 m.
The geometry test now uses the recorded pose near 4 s (−1.85, −2.47,
0.16 rad), with the target at (−0.10, −2.20). It still requires a clear
initial ray and unchanged navigable lane widths.

On `f47e990`, both recordings in the calibrated scene were valid and
contact-free. Search lost ID 0 at 2.436 s and expired at 18.436 s.
Predictive lost ID 0 at 2.368 s, recovered it at 14.540 s and resumed
Follow at 14.660 s, before the 18.368 s deadline. Both turns were hidden
in the first loss. Predictive lost track again at 15.288 s and held with
the last capture in an occupied cell. Both trials failed the complete
recovery gate. Neither generated a validated target path.

| Bend | Cube passed (s) | First known map cell (s) | Validated path before return |
| --- | ---: | ---: | --- |
| First | 6.878 | 15.360 | No |
| Second | 11.898 | Unobserved | No |

At 3.800 s, the last capture was in unknown cell (41, 30). On its near
side the recorded grid contained separate observable frontier groups
at x = 26–29 and x = 32–40. The forward boundary extended from x = 48
to x = 63. The selected observations advanced toward that forward
boundary, and the last capture remained unknown through the first
fresh return. The longer initial observation did not establish the
required known start or a traversable area through the first bend
before the cube reappeared.

### Predictive observations near the capture (#289)

When the last marker cell is unknown, look for a common viewpoint
covering both the near frontier and the forward openings. Face the
capture when that heading keeps all boundaries in the depth camera's
field of view. If the common viewpoint is unavailable and there is
one opening on each side, prefer a known free position from which the
near frontier is visible while facing the capture. A fresh grid can
then replace the observation with a validated forecast using the
original capture time and deadline.

Run Predictive alone from the built workspace with a fresh output
directory for each experiment.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  python -m docs.following.validate --scenario partitioned --predictive \
    --seed 284 --domain "$ROS_DOMAIN_ID" --output log/289/predictive-only
'
```

| Revision | Scene | Last capture (s) | Fresh ID 0 (s) | Follow (s) | Second loss (s) |
| --- | --- | ---: | ---: | ---: | ---: |
| `3d230ab` | partitioned | 0.892 | 14.152 | 14.280 | 14.696 |
| `3d230ab` | late_partition | 2.388 | 7.624 | 7.680 | 8.032 |
| `f2def19` | partitioned | 0.912 | 14.308 | 14.400 | 14.716 |
| `f2def19` | late_partition | 2.436 | 6.924 | 7.060 | 7.672 |

All four runs had zero contacts and failed the second recovery. On
`3d230ab` neither scene provided the 10 cm of measured displacement
needed for a second motion estimate. The late partition used the
shared view at 3.120 s. On `f2def19` the original scene selected
(0.85, −0.25) m at 1.620 s, then a shared view at 2.560 s. The capture
remained unknown. Six later observations provided at most 6.82 cm
of displacement to the final point. In the late partition both
captures were marked occupied. The marker returned while the robot
was holding. Neither scene provided a valid start for NavFn.

| Scene at `f2def19` | Bend | Cube passed (s) | First known cell (s) | Validated path | Robot passed |
| --- | --- | ---: | ---: | --- | --- |
| partitioned | First | 6.974 | Unobserved | No | No |
| partitioned | Second | 11.994 | Unobserved | No | No |
| late_partition | First | 6.906 | 8.020 | No | No |
| late_partition | Second | 11.922 | Unobserved | No | No |

In a separate controlled check, Predictive received the two test
grids from `test_a_shared_view_gives_way_to_a_new_forecast_after_mapping`
with the installed Home NavFn server. The first grid yielded a shared
observation at 4.0 s. The second grid exposed a bend. A 107-point
path passed validation and the bend test at 5.1 s. The predicted
marker moved from (2.628, 1.763) m to (2.654, 2.062) m by 5.7 s with
the same 1.0 s capture and 17.0 s deadline. Live SLAM coverage through
the bend before the first fresh return remains unverified.

## Recessed T

The original robot yaw reached about +0.26 rad on approach at 12 s,
putting the right entry approximately 0.71 rad off axis. The horizontal
half field of view is about 0.60 rad. The recessed screen leaves 20 cm
south to the initial robot centreline and 27 cm to the observed cube
route. It stretches from x = -1.12 to -0.24 m at y = -2.30 to -2.27 m.
Both posts leave 0.48 m on the east side and 0.59 m on the west.
Keep all three original commands, the same entry thresholds and the
16 s deadline. All three hidden-choice cases require the first wall
loss to include the first measured turn departure. A brief loss and
reacquisition before the fork does not establish a hidden choice.

The earlier `screen_hidden` run delivered 81 contact notifications to
the safety check and 80 to the separate name log. All 80 named the
screen. Recessed trials log the name and count from one callback.

## Capture time and actual entry

On `f33d50a181c7afb6504d9d1b3bec71951088f39c`, both recessed entries
were initially marked invalid using a position received before the
last RGB exposure. The cube truth stream runs at 5 Hz. For every
observed entry, require two adjacent truth timestamps bracketing the
exposure, at most 250 ms apart. Reject displacement inconsistent with
0.26 m/s. Target.accept limits speed to 0.26 m/s and Cube.move advances
on simulation time. The largest measured speed across all six observed
entry trials was 0.22 m/s. Subtract 0.26 times the absolute time
difference in seconds from the signed arm depth at each endpoint.
Require at least one lower bound strictly greater than 0.60 m.

| Recessed entry | Absolute exposure (ns) | Earlier centre y (m) | Later centre y (m) | Minimum arm depth (m) |
| --- | ---: | ---: | ---: | ---: |
| Left | 14144000000 | -1.9088 | -1.8648 | 0.6253 |
| Right | 13532000000 | -3.0978 | -3.1418 | 0.6330 |

Both updated trials prove entry and recovery. The entry criterion uses
the physical cube centre at a real ID detection, solely to validate the
scene. The marker face projects to about +0.588 and -0.585 m respectively
in odometry. Navigation receives the marker measurement alone.
The original right entries remain invalid with bounds of 0.4424 and
0.4409 m. The stricter hidden choice check invalidates tee_hidden and
screen_hidden. In recessed_hidden, the marker reappeared at 6.976 s
before the cube exited 10 cm along the arm.

The additional offset_hidden case uses the same recessed.xml walls and
cube commands. Only the initial robot y position changes to -2.66 m.
The starting sightline is 0.462 rad from the optical axis. Translating
the earlier robot path by this offset puts the wall on the sightline
from 0.70 s past the turn. Record the new origin in profile.robot_spawn
and in every pose entry as spawn. Use that origin to compare odometry,
ground truth and the map. All initial headings remain east.

## Baseline ledger

[All 23 Search runs](search-284.csv) retain the original revision,
initial verdict and a second evaluation of the same recordings using
`b014e7eb21165a56c4e4825cc7f784945e7e4d1b`. The two verdicts count
as one trial. In the audited column 6 passed, 10 failed and 7 were
invalid. Of 482 contact notifications, 333 occurred on valid trials
and 149 on invalid trials. The phases column counts each notification
under the most recently reported owner. The geometries column counts
available object names only. Blank values mean evidence was unavailable.
The first capture and first fresh columns refer to the first wall
loss, in scenario seconds.

Use `recessed_left`, `recessed_right` and `offset_hidden` for the
common T geometry. In the last case Search lost ID at 0.436 s and
reacquired at 7.644 s after the target turned. It resumed Follow at
7.800 s. A separate loss lasted from 8.732 to 18.184 s and Follow
resumed at 18.300 s. No contacts or spins occurred. Search failed
the declared passive termination criterion despite both recoveries.

Local raw records are in the 284 worktree under
`log/search-284/<scenario>/<scenario>/`. Preserve outcome.json and
the separately computed audit.json. The latter uses samples.csv,
events.json and navigation.jsonl with the same scenario and fixed
wall geometry. The top-level directory retains runs.log, additional.log,
partitioned.log, recessed.log, offset_hidden.log and audit.log. The
first three layouts predate the final validation rules. Rerunning the
commands above with the current evaluator applies the audited rules
to new observations. These baseline runs establish the controls and
cannot demonstrate a comparative improvement.

## Screen contacts in [#276](https://github.com/RaulIQ/robocell/issues/276)

For [#288](https://github.com/RaulIQ/robocell/issues/288), repeat the
[paired commands](paired.sh) for `offset_hidden`, `scan_return` and
`scan_late` with seed 284 and a fresh map per run. Record
`/local_costmap/costmap` separately. Subtract the `start` time in
`navigation.jsonl` from the grid header stamp to match `samples.csv`.

On `b911ee2`, default `scan_late` recorded 25 screen notifications.
At the first event (27.80 s), Nav2 was executing Search goal
`1a8c05b7e3e84c4d880e2c1dfd82b4d5` toward (1.804, 0.266) in odometry.
The robot was travelling at 0.184 m/s with a 0.22 m/s command.
The 27.15 s local grid had no lethal cell at the screen. The other
two baseline runs recorded zero contacts.

Starting clearing rays at 0.45 m still erased the near edge in
`offset_hidden`. At the first contact (9.70 s), Search had taken
over from trail Follow.
The command was zero but the robot was still moving at 0.218 m/s.
The first occupied screen cell along x shifted from 0.975 to 1.175 m.

The D415 clips depth along its optical axis. At the horizontal edge
of the image, the 0.45 m cutoff is 0.536 m along the ray. Allowing
one cell diagonal for grid rounding and rounding up to 5 cm gives
0.65 m. Both rolling costmaps now protect obstacle hits inside this
range from scan and floor clearing. A separate clearing-only layer
connects the starting footprint to visible space without deleting hits.
A moving obstacle can leave a stale mark until it can be cleared again.
In a separate `loss_recovery` run with seed 174 the robot resumed
motion after 2.946 s, just inside the 3 s limit.

With the new settings, the default `scan_late` grid still showed five
screen cells at 27.92 s. All six runs had zero contact notifications.
The other acceptance checks remain in force.

| Scenario | Search verdict | Predictive verdict |
| --- | --- | --- |
| offset_hidden | Failed, no passive stop | Invalid, missed the intended loss |
| scan_return | Failed, no recovery during Spin | Failed, no recovery during Spin |
| scan_late | Failed, no passive stop | Failed, no passive stop |

The six local traces and `pairs.csv` are under `log/paired-final-288/`
in the 288 worktree. This check covers the three reported cases once
per mode. It cannot establish a collision rate.
