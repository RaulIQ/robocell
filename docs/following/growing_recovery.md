# Predictive following as SLAM exposes a route

The robot resumed Follow in all five live double outages, but
none of the ten controlled live trials showed a supported turn
through an initially unknown bend. Two physical partition trials
recorded contact. [Results and plots](#6-integrated-results) ·
[Reproduction](#integrated-protocol-and-reproducibility).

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

## 5. Stabilizing a camera command

The first controlled matrix at 582b49d exposed a second source of
churn. In connected double at 13.72–14.47 s the endpoint remained
exhausted and the controller requested a turn to 0.456 rad. Twelve
slightly different position tuples rounded to the same (0.932, 0.196)
in metres. Navigation status repeatedly changed from executing to
canceling and canceled. Map yaw changed by less than 0.001 rad from
13.70 to 14.40 s. A requested view is not proof of actual rotation.

A test reproduced the goal replacement with just 0.02 mm of odometry
drift. Commit f396924 keeps the pivot for changes below 0.01 m in
the same cell. The current snapshot must still pass every robot,
ray, retirement, separation and visibility check. Different headings
can still change the goal. The CSV field `views` counts distinct
command tuples, including small changes. The field `surveys` counts
decisions issued by Inspection. Neither counts completed Nav2 actions.

## 6. Integrated results

**The live unknown-bend objective was not demonstrated.** The
[integrated CSV](results/growing-integrated.csv) contains 43 clean
launches and 59 loss windows on f396924, with 9 passes, 29 failures
and 5 invalid fixtures. No required configuration was omitted.
The [stage CSV](results/growing-stages.csv) retains the other 21
launches, including stress runs and the pre-correction pilot.
Two extra right-entry tests are included in the 43. The preceding
[reference scores](results/growing-baseline.csv) cover 11 launches.
Empty error fields mean no aligned predictions, never zero error.

### Controlled outages against b234f20

One confirmation per cell. Travel is measured in metres during
loss. The supported subset counts only travel while predicted
distance remained on the verified route. Coverage gives moving
bins / all forecast bins / eligible bins. Time is from capture to
accepted Follow. Medians use all forecasts for historical comparison.

| Map and bends | Pass before → after | Follow s | Travel | Supported | Median m before → after | Coverage |
|---|---|---:|---:|---:|---:|---:|
| Full 1 | yes → yes | 15.012 | 1.890 | 0.393 | 0.038 → 0.032 | 35 / 127 / 143 |
| Full 2 | yes → yes | 12.548 | 0.819 | 0.759 | 0.529 → 0.387 | 97 / 100 / 116 |
| Partial 1 | no → no | — | 0 | 0 | — → — | 0 / 0 / 155 |
| Partial 2 | no → no | — | 0 | 0 | — → — | 0 / 0 / 132 |
| Initial scan 1 | no → no | — | 1.087 | 0.175 | 1.156 → 1.122 | 27 / 142 / 155 |
| Initial scan 2 | yes → yes | 13.832 | 0.007 | — | 0.703 → — | 0 / 0 / 132 |
| Live 1 | no → no | — | 0.059 | 0 | 0.706 → 0.632 | 34 / 131 / 155 |
| Live 2 | yes → yes | 12.192 | 0.799 | 0.229 | — → 0.755 | 57 / 81 / 115 |

Both full-map outcomes survived. Full single reached the strict path
gate at 3.06 s, estimated entry at 6.10 and actual entry at 6.552.
Its moving-only median rose from 0.166 to 0.318 m. The low overall
error includes 9.20 s of clamping. Full double still failed to
predict the second bend. Even the first legacy turn at 2.93 did
not meet the stricter extension test. These are control passes with
mixed coverage and accuracy, not evidence that every measure improved.

In the initial-scan double, the last fresh capture by recorder
receipt was at 2.128 s. The controller used 2.332 s, received by the
recorder after 528 ms. The two subscribers have different delivery
times. There are no matching decision rows for the scored capture.
Keep the accepted resumption and report unmatched, with no attributed
movement or episode CPU estimate. Do not realign to a stale frame.
Whole-trial CPU counters remain available.

![Travel attributed by command and remaining route](results/growing-travel.png)

### Five launches per critical live condition

| Condition | Valid | All losses recovered | Predictive episodes with Follow | Launches with contact |
|---|---:|---:|---:|---:|
| Single outage | 5 | 0 | 0 | 0 |
| Double outage | 5 | 5 | 1 | 0 |
| Single wall bend | 5 | 0 | 0 | 0 |
| Partitioned | 5 | 0 | 0 | 2 |
| Late partition | 5 | 0 | 0 | 0 |

In all ten live outages the first vertex was known at capture and
the outgoing probe was unknown. That probe became mapped at
2.58–3.88 s for single and 2.58–2.72 s for double. The reference
times were 2.54 and 2.52 s. There is no evidence of earlier
exposure. A single cell is insufficient to identify a free arm.
The second vertex in double remained unmapped. None of the ten
runs produced a strict outgoing path or moving outgoing estimate
before return. The robot never passed the outgoing test while hidden.
No pair of consecutive bends was predicted during one loss.

Live single had one to five validated path tickets per launch,
versus 15 in the reference. Despite fewer tickets, two of the five
runs had a measured regression. Median hold across runs was 11.42 s.
The confirmation had an early last capture at 1.904 s and only
0.059 m of total motion. It shows a short directional detour and
a prolonged stand-off hold. The reference briefly supported the
outgoing corridor. Fewer plans alone cannot establish progress.

![Same six instants on the baseline and integrated live single](results/growing-sequence.png)

Each panel uses the last available decision and its own grid,
with prior view commands accumulated in green. Red and blue are
independently registered evaluation truth. A diamond can persist
during hold. The action strip below leaves telemetry gaps unfilled.

![World coordinates and recovery actions during loss](results/growing-timeline.png)

Double resumed in 12.192–13.492 s. Three launches were observation
only and one had 0.048 m of supported travel. Only confirmation
passed the 0.20 m motion test. It acquired 434 relevant free bins
and used five validated tickets. A legacy turn at 5.88 s preceded
the target crossing at 6.912 s, but the reconstructed path passed
to the side of the real outgoing leg. Moving-only median error was
0.824 m. The exhausted view at 12.16 s requested yaw 0.537 rad.
Map yaw changed from 0.283 to 0.333 by 13 s. No further map arrived
before reacquisition at 14.404. The contribution of the view to the
return cannot be isolated. The robot crossed the first leg at
19.98 s, after Follow had resumed.

![Live double showing a view, a frontier and an exhausted survey](results/growing-views.png)

No validated target paths appeared in any of the fifteen physical
wall trials. In partitioned the first loss resumed by observation
in all five, then the second failed. Two runs had four and three
contact notifications respectively, clustered at 15.86–16.06 and
17.84–17.98 s. The first onset coincided with the new claim, the
second preceded it. Both followed ordinary Follow. Neither trial
used the new survey action. This timing does not establish cause.
The 0.19 m warning fired in three partitioned losses, including one
without contact. These results rule out a collision-free claim.

### Junctions, safety and cost

No recorded loss crossed the historical wrong-arm gate. No spin
was recorded in the integrated matrix. Neither observation proves
ambiguity handling correct in a complete scene. The controller can
lack the evidence to declare two credible branches.

| Junction | Result | Interpretation |
|---|---|---|
| tee_left | Pass | Observed entry, returned by observation |
| screen_left, recessed_left | Fail | Entry established, no accepted return |
| tee_right, screen_right, first recessed_right | Invalid | Required right entry not established at capture |
| Two extra recessed_right launches | Fail | Both established entry, both held for braking on 154 decisions each |
| tee_hidden, screen_hidden | Invalid | Loss interrupted before the required crossing |
| recessed_hidden, offset_hidden | Fail | No scan and no required passive result |

The two right repeats were added after seeing invalid launches.
All are reported. On offset_hidden the raw log contains 21 existing
observation decisions then 135 unknown decisions. The scanner's
one-shot behavior is exercised by the unit test for a pending plan
at a two-arm junction. This live trial did not demonstrate it.
Converting every unknown into a scan would erase the distinction
between missing evidence and true ambiguity.

The median of the 43 trial CPU medians was 12.82 ms. The maximum
individual tick consumed 1385.50 ms in full double. This is a material
timing risk relative to the 500 ms freshness budget. It is not a
real-time guarantee. Profile the whole decision before attributing
that peak to a particular stage. Full double issued no survey commands.

The CSV repeats trial-level verdict, recovered flag, CPU summary,
contacts, wrong-arm count, scans, passive status, minimum target path
clearance and median absolute along-route stand-off error on each loss
row. Count these once per trial. Episode columns include matched
reports, timing, bin counts, ticket counts, withdrawals, position
errors, robot clearances and movement. Null time or error means
unavailable. The tuple strings (True,), (False,) and () denote
known, unknown and unavailable registration. The post-run unmatched
flag and whole-trial CPU columns were added after finding the capture
mismatch. No turn, freshness or success threshold changed.

### Thesis interpretation and next experiment

The revalidation test isolates a real waypoint-selection failure.
The repeat series also shows why the correction cannot carry the
thesis claim. Live single lost outgoing support despite seeing a
point past the corner. The dominant failure in physical trials
occurs earlier, before any validated forecast. The new survey
issued commands in just one of 25 critical launches. The stage
evidence does not support a causal gain from active observation.

The same seed fixes commands and simulated noise configuration.
It does not fix callback order, map corrections, database timing,
pose registration or when a subscriber receives a frame. A vertex
can be mapped by a wall. Pose drift can move a free bin. Stopwatch
attribution cannot separate wheel inertia from a new action. These
are single-machine trials, with one control per ideal map, repeated
fixed-seed observations and no hardware generalization. In particular,
the single-bend reference extension was absent on all five new
live launches. A replay improvement is insufficient to claim better
end-to-end following.

Use the experiment as a negative result and a reproducible method
for separating visibility, prediction, action and reacquisition.
The next experiment should record candidate counts after each veto
on the same capture and grid, alongside accepted Nav2 goal IDs and
actual camera yaw. Compare known-floor connectivity, clearance,
retirement and visibility before changing thresholds. Investigate
the partition contact separately at the Follow-to-recovery handoff
with a stopping-distance trace. Preserve clearance and the original
clock. A hardware trial would be premature.

## Integrated protocol and reproducibility

Production revision `f396924260f00aa817b44b762a84aaf448c93030`.
The final offline scorer also handles unmatched reports.
Each serial run used a fresh output directory and process, ROS domain
89, Cyclone DDS, headless MuJoCo with EGL and the existing developer
image. No reused RTAB-Map database, changed profile, landmark prior,
new sensor, manual waypoint or extension of the timeout. Each critical
condition has one confirmation run and four repeats with the same
seed. Two additional right-entry checks are kept separately by path.
A pass refers to the original validator for the **whole trial**.
A recovery class refers to one loss. Trials without the required
visibility or branch history remain invalid even if the robot moved.

Run in a fresh checkout with the same image, from the repository root.
The validator deliberately refuses to overwrite a trial. Keep the
original paths when regenerating figures. Raw captures, maps, TF,
action events and controller telemetry stay in the local log tree.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash
python -m colcon build --packages-up-to robocell_sim
source install/setup.bash
export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
root=log/289/growing
run_trial() {
    local phase=$1 mode=$2 scenario=$3
    shift 3
    python -m docs.following.validate --scenario "$scenario" --predictive \
        --seed 284 --domain 89 --output "$root/$phase/$mode/$scenario" "$@" \
        || echo "Review $phase/$mode/$scenario"
}
for mode in full partial connected; do
    case "$mode" in
        full) flags=(--full-map) ;;
        partial) flags=(--partial-map) ;;
        connected) flags=(--partial-map --initial-scan) ;;
    esac
    for test in single_bend_outage double_bend_outage; do
        run_trial confirmation "$mode" "$test" "${flags[@]}"
    done
done
for phase in confirmation repeat2 repeat3 repeat4 repeat5; do
    for test in single_bend_outage double_bend_outage single_bend partitioned late_partition; do
        run_trial "$phase" live "$test"
    done
    if [ "$phase" = confirmation ]; then
        run_trial confirmation live recessed_left
        for test in recessed_right offset_hidden tee_left tee_right \
                    tee_hidden recessed_hidden screen_left screen_right screen_hidden; do
            run_trial final live "$test"
        done
    fi
done
for phase in branch2 branch3; do
    run_trial "$phase" live recessed_right
done
results=docs/following/results
python -m docs.following.growing "$root"/{confirmation,repeat2,repeat3,repeat4,repeat5,branch2,branch3} \
    "$root"/final/live/{recessed_right,offset_hidden,tee_left,tee_right,tee_hidden,recessed_hidden,screen_left,screen_right,screen_hidden} \
    > "$results/growing-integrated.csv"
python -m docs.following.growing "$root"/{retention,observation,exhaustion,isolated} \
    "$root"/final/{full,partial,connected} \
    "$root"/final/live/{single_bend_outage,double_bend_outage,single_bend,partitioned,late_partition,recessed_left} \
    > "$results/growing-stages.csv"
python -m docs.following.growing log/289/improvements/{final,physical} \
    > "$results/growing-baseline.csv"
python -m docs.following.growing_plots "$results"
```

The loops group conditions for readability. Actual order on the
stable revision was the nine final junction runs listed above,
repeat2 through repeat5, confirmation, then branch2 and branch3.
The first twelve launches under final are pilots, excluded by revision.
The last pilot, recessed_left, overlapped the pivot edit and is retained
only as an engineering trace. The stage CSV command needs the pilots
and the earlier stage recordings. Baseline replay needs the archive.

To reproduce the earlier stages, use the source in the following
commits with the same build and run_trial commands. The stage CSV
records the parent revision and SHA-256 of the launch-time source.diff
before each commit. Report prose was added after the runs. Exhaustion
also predates the extra offline coverage columns.

| Phase | Implementation | Conditions |
|---|---|---|
| retention | 6c65eb7 | Both live outages |
| observation | 802ae6f | Live single_bend, partitioned, double_bend_outage |
| exhaustion | 582b49d | Connected, live, full single outage, overlapping domains 89, 87, 88 |
| isolated | 582b49d | Full single outage alone |

### Cost and ownership

The perception and action interfaces are unchanged. Motion estimates
come from odometry captures. The map transform binds them to the
current grid. Junction selects the admissible region before the
existing bounded planner runs. Recovery owns the reservation and
deadline. Nav2 owns base motion. Forecast state and CPU time are
additive telemetry. No evaluation pose, future observation, fixture
wall or target command enters these decisions.

For R reached cells and B eligible boundary cells, additional work
on a missing view is O(R + B log B) for flood and ordering, with
O(R + B) space. At most four positions, three headings and 24
samples per heading are evaluated. Each ray costs linear time in
its grid length. Each position requires a clearance square of side
2 ceil(0.19/resolution) + 1 and a pass over retired poses. For P
path samples, retreat detection costs O(P) and revalidation checks
the sampled segments with the original clearance predicate. Neither
changes the target planner's search budget. Thread times exclude
other ROS processes, navigation execution and time blocked on I/O.

### Verification

The four-package build passed. The full pytest run passed 1,628
tests. Colcon reported 1,420 tests, zero skipped and zero failures.
The unscoped result walk also reported an existing dangling
`build/robocell_sim/launch/follow_slam.launch.xml` symlink.
A second result walk on just the fresh pytest, xUnit and CTest XML
confirmed the same totals. All five EO checks passed. These suites
overlap and their totals should not be added.

```bash
python -m colcon test --packages-up-to robocell_sim
python -m colcon test-result --verbose
python -m pytest src docs -q
export MYPYPATH=/ws/typings
.venv-eo/bin/python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 -o python_files= -q
```

The EO environment was mounted read-only from the adjacent
robocell-integration-276-285 checkout. The tests ran on this tree.
