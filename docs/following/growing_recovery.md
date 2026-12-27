# Predictive following as SLAM exposes a route

## Reference and predeclared tests

The reference is [b234f20](predictive_map_improvements.md). Its final
and physical recordings were made at production commit 2ab5064.
[Original comparison](predictive_map_comparison.md), [protocol](protocol.md)
and [raw baseline scores](results/growing-baseline.csv) retain the
original gates. We use 284 in every call, including five independent
process launches per critical live condition. These measure timing
variation for a fixed seed. They do not sample different trajectories.

The following complementary measures were fixed before changing
production. They apply equally to both versions. All times are scenario
seconds. The [offline scorer](growing.py) uses the original registrations,
wall fixtures, 0.5 s freshness limit, 16 s capture deadline and complete
100 ms bins. It never publishes to ROS.

- Keep the original 0.1 m directional turn test within 0.35 m of
  a vertex. Also require an outgoing point on that same path with
  longitudinal projection between 0.30 and 0.60 m and absolute
  transverse error at most 0.30 m. Six grid cells exclude short local
  deflections. The position gate uses the same window. We distinguish
  entries including an endpoint from entries with no outstanding travel.
  These are per-bend events, not a proof of all intervening motion.
- Keep the original target passage and robot departure tests. Record
  first vertex map coverage, coverage at loss, path and position times
  during loss, target and robot times and whether the latter occur in
  the episode. A known vertex may be occupied. For the primary claim
  require unknown at loss, newly mapped before return, a qualifying
  path, at least 0.20 m of non-exhausted predictive movement, fresh ID 0,
  accepted Follow within budget and no contact. A stricter reading
  also requires the robot to traverse the outgoing leg while hidden.
- A report supports the next interval up to the next decision or
  250 ms, whichever is earlier. Sum support time and count withdrawals
  before the window ends. Significant path change means a new ticket
  moves the registered endpoint or changes arc length by at least
  0.20 m. Regression means an adjacent estimate drops at least 0.20 m
  in projected progress along the evaluation route. Projection near a
  vertex can switch segments. A disappearing path is a support loss.
- For speed v and capture t0, excess is max(0, |v| (t − t0) − L)
  for verified path length L. Score the last aligned estimate in each
  bin as before, then remove bins ending in positive excess. Report
  median and maximum error for both. Repeated endpoint reports can be
  accurate if the cube stops. They are never evidence of further motion.
- Sum sampled displacements under passage/frontier directives, their
  zero-excess subset and observation directives separately. This is
  attribution by time, including possible coasting. The legacy column
  also interrupts windows on asynchronous action messages. Classify
  resumed Follow with at least 0.20 m of zero-excess motion as predictive,
  with lesser path evidence as limited, and without a path as observation.
  Turn success is an additional independent criterion.
- Count newly free 5 cm world bins within 0.40 m of the evaluation
  route at window end relative to capture. Pose registration can move
  bins. Count robot samples closer than 0.19 m to a static wall as a
  clearance warning, separately from contacts, braking and unsafe path
  rejections. This conservative centre-distance diagnostic is not a
  swept-footprint proof. CPU measures thread time per recovery decision
  when instrumented. Old recordings lack that counter.

## 1. Diagnosis

Replaying the baseline captures with their exact map stamps,
transforms and the same Search, Junction and Clearance predicates
reproduced the following events in live single. The time of the
last exposure was 2.340 and the deadline 18.340.

| s | Evidence |
|---:|---|
| 4.460 | First legacy turn. The path ends at (2.40, 0.25) in map coordinates, short of the outgoing leg. |
| 6.110 | First extended path, length 1.745 m, endpoint (2.45, 0.65). |
| 6.980 | Actual outgoing crossing. |
| 7.180 | Endpoint falls to (2.40, 0.05) despite the prior path passing the current checks. |
| 8.570 | A 1.199 m route reaches (2.40, 0.65). The position is clamped with 0.413 m excess. |
| 9.380 | A 0.699 m route ends at (2.25, 0.30), with 1.123 m excess. |
| 12.880 | Recorder receives navigation success. |
| 12.900 | Next stamped decision holds after the stand-off is retired. Receipt is 12.920. |

At 9.380 the selected arm grew from 262 to 313 cells. There was one
arm, no frontier choice and no occupied or excluded sample on the
reprojected prior path. The endpoint still had two free rings inside
the arm. Waypoint maximizes its optional square radius up to 35 cm
before minimizing distance to the tip. It now preferred cell (55,24)
over (58,31). The old endpoint and path passed current Clearance.
The original reuse condition required equal grid geometry and waypoint.
Frame changes also triggered requests at 6.200 and 13.300 on unchanged
map stamps. All 15 requests succeeded, five changed the route
significantly. The outgoing extension lasted 1.880 s in total with two
withdrawals. Only 27/155 bins contained a moving estimate, versus
139/155 including endpoints. Excess persisted 11.160 s.

Live double went from observation to unknown at 4.710 s. In the
physical trials the planner never received a usable start. The
partitioned capture remained unknown during the first loss, and the
second was blocked. Single bend had no observation candidates on
its only grid. Observation alone recovered one partitioned loss.
None of these trials supports a claim of predictive cornering.

## 2. Retaining a verified continuation

On a new grid, keep the existing identical-choice fast path. For a
sole passage on both snapshots, consider a retreat only if the new
waypoint is at least 0.20 m from the old endpoint but within 0.20 m
of a prior sample. Require equal resolution, the same capture cell
on the new grid and yaw correction below 0.01 rad. Anchor the first
point at the transformed capture and check every segment against
the new admitted area and clearance. Otherwise replan as usual.
A new capture starts its own episode. This is deliberately weaker
than a monotone distance constraint. A different arm, extension,
ambiguous choice or failed validation cannot reuse this shortcut.
Incremental splicing would need a second join and clearance check
and a global waypoint penalty would affect unrelated choices.

The recorded pair at 8.57 and 9.38 now retains the leg in replay.
Replacing one traversed cell with unknown or occupied space invalidates
it. In one new launch per outage (retention rows in the stage CSV),
live single still timed out. There were four validated routes, no
withdrawal after 9.38, median error 0.443 m and 36/155 moving bins.
Live double resumed by observation at 14.52 with no paths. The change
can prevent one retreat but does not create missing space or guarantee
that the target stays within the forecast. Different map histories
prevent attributing the full change in error to retention.

## 3. Active observation in the absence of a route

Keep the existing Lookout selection, including its shared view of
multiple incomplete openings. Only a moving track with insufficient
geometry, no selected view and no braking veto reaches Inspection.
An invalid grid now fails at the snapshot boundary. Two credible
arms still go directly to the existing scan reservation. A scan
request waits for outstanding work to finish and cannot repeat in
the waiting state.

Inspection uses the existing 6 m flood (at most 12,000 cells).
Take reachable boundary cells within 1.5 m of the last sighting,
inside the forward 45° half-cone of the observed approach, adjacent
to unknown space in the grid. Require at least 0.10 m of direction
evidence. Sort by cell coordinates, stride by ceil(n/24), and aim
at the first, middle or last boundary cell. Test the current pose,
steps of 0.30 and 0.60 m toward the sighting and a nearby prior
goal on the approach (at most 0.10 m extra via that point).
Require the existing 0.19 m clearance square, known direct ray,
stand-off and exclusion of retired positions within 0.20 m.
Nav2 still executes the pose including rotation in place.

Score a pose by N/(1 + T), with T = distance/0.26 + |wrapped turn|/1.5
in seconds. Require T below the remaining budget and either 0.20 m
of translation or 0.25 rad of rotation. These are nominal costs,
not a promise of arrival. N counts at least three sampled edges
0.55–3 m from the base visible through known space from the displaced
depth camera, using the existing horizontal half-angle
atan(16 tan(20°)/9). This measures possible exposure of a boundary.
It cannot know whether an unseen wall lies immediately behind it.
The 2D test omits height and uses cell-centre rays. Equal scores
keep the first candidate. The original cancellation, retirement,
freshness and deadline checks still govern every command.

On the observation-stage launches, the new survey fallback was
never dispatched. Single bend had no clearance square at the robot
(cell 10,16) and gained no relevant bins. Partitioned used seven
existing poses, gained 67 bins and missed recovery. Double resumed
by the original view at 14.76 s, gained 242 bins and never mapped
the second vertex during loss. No earlier exposure was demonstrated.
Unit tests isolate a useful turn, a closed wall, retirement and
insufficient time. They establish feasibility under controlled
visibility, not a benefit in these three trials.

## 4. Exhaustion and renewal

Let L be the arc length of the validated path, and s the displacement
given by the original capture speed and elapsed time. Each map is
resolved against the same observed track. Revalidate or plan first.
Report predicting for 0 < s ≤ L, exhausted for s > L. Keep the
endpoint and excess in telemetry for historical comparison.
The robot can finish the known stand-off behind that endpoint,
including the existing sightline adjustment at the end of a passage.
Clamping makes the stand-off relative to the supported end. Actual
target separation may increase while the endpoint stays fixed.

When that action is unavailable, test a rotation at the current
position with the same visibility, clearance, separation and time
gates, looking along the final 0.30 m of the path (or the whole
shorter path). This cannot authorize a shortcut across the bend.
A view is counted as observation even when reporting the endpoint.
Without a view, hold. New information can extend the route, return
it to prediction, invalidate it or resolve it as ambiguous on any
tick. Only a new sighting can start another clock. The test with a
retired stand-off previously held despite visible unknown space.
A second test switches from exhausted to predicting as a corridor
grows at fixed time, keeping both original timestamps.

For the integrated runs we also record the first time the point
0.30 m down each outgoing leg is mapped, and its status at loss.
Like the vertex this is occupancy coverage, including occupied
cells. It helps distinguish seeing a corner from seeing around it.
It cannot replace the predeclared unknown-vertex test.

Three overlapping single-bend runs in separate ROS domains all
failed. In the initial-scan run 12.84 s were exhausted and median
error was 1.128 m overall versus 0.057 m during supported motion.
In live SLAM one decision used 370 ms of CPU and no predictive
travel was measured. In full the last capture was at 1.484 s with
12 detections and a Nav2 acknowledgement timeout. The same full
condition passed in isolation. We retain all four rows. Contention
is a plausible confound, so run the entire integrated series serially
and keep these stress results separate.
