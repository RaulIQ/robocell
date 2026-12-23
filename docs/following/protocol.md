# Paired recovery protocol for #285

Freeze the following design before enabling Predictive. Production source
is `c62b3dd4725cd73f0cc8acf909e3b20b1dbe7d05`. Use a clean checkout with
the same evaluator for all 46 trials. Do not feed any evaluation information
to production. Keep failures, invalid fixtures and incomplete runs, without
reruns or changes to gates. Report both arms and compare only pairs with
two valid fixtures. One sample per mode and seed cannot establish statistical
superiority.

## Execution

Run [all 23 fixtures](trials.md) in the order in [paired.sh](paired.sh).
Use only seed 284, once per mode per fixture. Run Search immediately
before Predictive in each pair. The sole control change is
`predictive:=true`. Each call creates a new process, output directory
and RTAB-Map database. Use the same production navigation, visual fusion,
depth SLAM, native 14.7 Hz RGB-D, ID 0, 1 m stand-off and 16 s deadline
from the last fresh capture. Only partial has 1.4 m grid range.

Use the fixed MJCF layout, duration, route, speed and phase commands in
[trials()](scenarios.py), recorded in scenarios.json. Start the robot
at (−2.1, −2.5), y = −2.66 for offset_hidden. Start the cube at
(−1.1, −2.2), y = −2.57 for observed arm entries, z = 0.05. Face east.
Use the existing cube controller, capped at 0.26 m/s and 1.5 rad/s.
After reaching the endpoint hold position except for scan_return and
scan_late, which reverse from 7–10 s and 23–26 s respectively.
Record actual commands, captures and action states. For operator_cancel
stop 1 s after the first Search goal or Predictive travel with a goal.
If none occurs, report the missing cancellation.

Run from the worktree root after the documented build. The read-only Git
mount lets the validator record the checkout revision. Preserve command.txt,
source.diff, profile, logs and raw telemetry as in [trials.md](trials.md).

```bash
gitdir=$(git rev-parse --path-format=absolute --git-common-dir)
docker compose -p rc285 run --rm -T -e ROS_DOMAIN_ID=85 \
    -v "$gitdir:$gitdir:ro" dev bash docs/following/paired.sh \
    > log/paired-285.log 2>&1
```

Separately run the six documented regression gates on the same production
code in default mode. Use seed 192 and `--visual-fusion` for
corner_reacquisition, corner_timeout, corner_cancel and blocked_search.
Run corridor at 202 and corridor_occlusion at 201 with their automatic
camera and fusion profiles. Keep their original limits, including 2 s
for corner_timeout.

## Verdicts and diagnostics

Apply [the original gates](occlusion.py) and [contact rule](metrics.py)
unchanged. A fresh capture can be 10 ms ahead through 500 ms behind the
clock. Require a gap over 500 ms with physical wall occlusion and all
fixture-specific entry, map and turn checks from [trials.md](trials.md).
Retain every contact notification even on invalid fixtures. Any contact
fails a valid trial. Count same-ID recapture and resumed ordinary Follow
separately for every gap. Require both before the original expiry and
before the next loss for a recovery. Report latency from last capture.
Scans, operator stop, narrow passage and passive scenarios keep their
own required outcomes. A return before a scan cannot prove spin cancellation.

Use [comparison.py](comparison.py) offline. Use scenario seconds in the
tables. Match the absolute capture stamp for each episode. During each
wall loss, score from 0.5 s after capture up to the earliest of new
capture, 16 s, operator cancellation or last sample. Require map-frame
predictions at their issue stamps. Invert the plan's logged map-from-odom
transform and register odometry to the simultaneous robot world pose.
Use timestamp order, linear interpolation and wrapped yaw between
bracketing samples at most 250 ms apart. Never extrapolate, carry
forecasts forward or reconstruct estimates after a return.

- Report median Euclidean target error in metres. Take the last aligned
  prediction in each complete 100 ms half-open interval. Count empty
  intervals as missing, including Search, which supplies no forecast.
  Report minimum planned centre-to-wall distance over registered path
  vertices against the fixture's wall boxes. This measures a target path,
  not robot footprint safety.
- At each aligned robot sample use the absolute error of the target's
  lead along the directed reference route relative to 1 m. Project to
  the nearest segment and extend the first segment behind the cube.
  Report the median. Projection near a corner can switch segments.
- At each bend report the first registered live grid with a known vertex
  cell under the 150 ms rule in #284. This alone cannot establish
  manoeuvrability. Require a single predicted path with a vertex within
  0.35 m of the bend and at least 0.1 m progress each side within 45°
  of the corresponding direction. Report the first such path while
  hidden and separately whether it preceded target passage. Use the
  original 8 cm approach and 10 cm departure gate for target passage.
  Use the robot's first position 0.1–0.5 m down the outgoing leg within
  0.35 m cross-track. Report the fresh capture ending the gap containing
  the crossing. Leave missing observations blank.
- Count wrong turns by loss with robot x ≥ −0.25 and displacement
  over 0.60 m north or south of the T centre (y = −2.5) into the
  opposite arm, or either arm with no observed choice. Count unnecessary
  scans by distinct Spin UUID beyond one in hidden T and scan cases,
  beyond zero elsewhere. Count target planning attempts by distinct
  (request, capture, positive plan number), expiries by search-expired
  events and cancellations separately by request and terminal status.
- A successful passive stop needs exactly one successful Spin, passive
  entry by deadline and sustained rest through the deadline with the
  prescribed absence or late return. Count any resumed Follow or failed
  rest after passive entry as a restart flag. Allow the same 1 s settling
  and speed, command and heading thresholds as #284.

Publish every outcome, valid paired counts and distributions with example
traces. Distinguish missing evidence from measured zero.

### Recording details

Apply the recovery window in integer simulation nanoseconds. For the
diagnostic bend table use the same geometric thresholds on stamped
target truth. Keep the #284 verdict from the original sample stream.
Associate each path with its own loss number and return time, even when
the target traverses the bend during a different loss. Keep incomplete
recordings as rows with a reason. Without evidence beyond passive + 1 s
or positive evidence of renewed Follow leave the restart field empty.
Lease cancellations are requests observed during a Predictive reservation
and may include release of ordinary Follow. Search has no reservation.
Navigation terminals include all action IDs through shutdown. Identify
the owner and timing separately before attributing a cancellation.
