# Hidden marker fixtures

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
    for name in bends_1 bends_2 bends_3 bends_4 tee_left tee_right tee_hidden partial \
                scan_return scan_absent scan_late covered_stop narrow operator_cancel
    do
        python -m docs.following.validate --scenario "$name" --seed 284 \
            --domain "$ROS_DOMAIN_ID" --output "log/search-284/$name" || echo "Check $name"
    done
  '
```

All scenes use production navigation, visual fusion, depth SLAM, the
native 14.7 Hz RGB-D profile, ID 0, 1 m stand-off and a 16 s search
deadline from the last fresh capture. The robot starts at (-2.1, -2.5)
facing east. The cube starts at (-1.1, -2.2), or (-1.1, -2.57) for
observed entries, facing east at 5 cm centre height. Only the cube
receives scripted motion. Its own world pose drives the existing route
controller. Commands are capped at 0.26 m/s and 1.5 rad/s. The screen
intercepts the oblique sightline before the first turn. The two observed
entries instead pass south of it on the identical T layout.

| Scenario | Simulation seconds | Intended sequence |
| --- | ---: | --- |
| bends_1 through bends_4 | 33, 41, 49, 57 | Lose ID before turning north, then add east, north and west turns. Resume Follow. |
| tee_left, tee_right | 36 | Observe entry into the north or south arm, lose ID, resume in that arm. |
| tee_hidden | 32 | Lose ID before choosing an arm, stop and scan once, remain passive. |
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
