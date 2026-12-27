# Predictive recovery on growing maps

The [six baseline runs](predictive_map_comparison.md) at the start of
this work exposed a disconnected camera footprint, repeated out-of-arm
plans and a possible race between occupancy and costmap updates. We
kept those recordings and applied the [existing protocol](protocol.md)
to new processes, once per configuration. An accepted Follow action
after a fresh ID 0 determines recovery. We evaluate predicted travel
and prospective turns separately.

## 1. Connecting the initial observation

A camera-only map left the robot at unknown cell (21, 53), 10.77 cells
from the nearest free centre. The 10 cm odometry footprint in Charted
cannot span this gap and only augments Home. Turning the camera in place
would also leave a blind region. With `--partial-map --initial-scan`,
one ideal short-range planar sensor at the base observes all azimuths
at spawn out to 0.65 m. This covers the 0.45 m blind zone plus the
7.7 cm mount offset and more than two 5 cm cells of overlap. Each ray
uses the camera simulator's wall traversal. Even a near obstacle blocks
the cells beyond it. This assumes a clear view around the chassis at
floor level and extra short-range hardware. It runs once, independently
of target motion. All later updates use the original depth camera.
Both consumers receive the same masked map. The original camera-only
mode remains available.

The regression tests exercise both modes, the footprint corners,
connectivity, two near obstacles and their shadows, and retained
observations through an L turn. All 57 focused checks passed.

### Initialization trials

Both trials used `dc21374b48d96bc56f45c9c30d5ed905e5df3333` plus the
saved source diff with SHA-256
`887ac985dc316ebd08f779650f79222ef81f48d9f6abe5b12a4d64cb7d07111f`.
This is the exact code in the first implementation commit.
Both saw ID 0, started ordinary Follow at 0 s, moved before loss and
passed the outage fixture checks. The first vertex was already known.
The second stayed unknown in the double. Both runs had zero contacts,
one validated path, no turn prediction, no observation viewpoint and
no travel directive under prediction.

| Bends | Initially connected cells | Pre-loss m | Distinct maps | New free cells | Last / fresh / Follow s | Loss travel m | Median / max m | Coverage |
|---|---:|---:|---:|---:|---|---:|---|---|
| 1 | 1147 | 0.048 | 9 | 15 | 2.352 / — / — | 0.053 | 0.958 / 0.958 | 154/155 |
| 2 | 1186 | 0.052 | 45 | 528 | 2.344 / 15.332 / 15.440 | 0.065 | 0.870 / 1.771 | 123/124 |

The single timed out. The double recovered while holding. In the single
the selected endpoint (1.575, 0.375) lay only 7.3 cm from the observation
(1.557, 0.304). The path exhausted immediately and the observed trail
plus prediction could not establish the 1 m stand-off. Map growth over
the entire double includes motion after the return.

## 2. A path through the selected passage

In the earlier live single, Passages cut the approach behind the
sightings and searched four-connected known floor within 6 m and
12,000 visits. Wave filtered the depth bands for 30 cm width, with
an entrance exception, and separated persistent arms. Junction used
observed crossings to exclude alternatives. It requested a view for
an unresolved frontier, or used Waypoint near the tips of the only
supported passage. Two persistent unresolved arms still require a scan.

At 4.480 s the robot could reach 833 cells. The selected arm contained
195. The old adapter sent the metric sighting and waypoint in `map`
to Home with `use_start`. Home received a static layer plus inflation
and a 10 cm goal tolerance. It never received the selected arm. The
adapter then checked the exact connectors and sampled all cells touched
at diagonal transitions, requiring passage membership and a known free
5 cm square margin. The first failing cell (46, 25) and all eight
neighbors were free. Replaying the same transform and grid reproduced
the mismatch. A separate four-neighbor search discovered 162 cells
before reaching (58, 26) from (41, 23). Its 31-cell detour passed
Clearance. Occupancy inflation and rounding alone cannot explain this
exclusion.

![The recorded NavFn path and its replacement on the same live grid](results/passage.png)

Numbers in the inset are occupancy values. In and out indicate passage
membership. The blue-green background distinguishes reachable floor
from the subset admitted for the target.

| Option | Consequence |
|---|---|
| A. Mask Home NavFn | Endpoints alone cannot transmit a passage. A temporary mask on the shared costmap would also affect robot navigation. An isolated layer or server would need its own map lifecycle and synchronization. |
| B. Reconstruct in the selected region | A bounded predecessor walk on the exact selected grid reaches the same waypoint. The original flood precedes width and arm filtering, so retaining its parents directly could reintroduce excluded cells. |
| C. NavFn then fallback | This still needs B, plus asynchronous failure handling and the costmap handoff before trying it. No measured benefit justified both. |

We chose B. `Admitted` implements the existing planning interface.
`Clearance.route` checks both endpoints, records parents only through
safe cells and checks the resulting metric path again. The previous
NavFn adapter remains available for replay and cancellation tests.
Nav2 and NavFn still plan robot motion. The extra memory is one
predecessor per reached cell plus the queue, bounded by the local
survey. Work is linear in inspected cells at fixed resolution and
margin. On this recorded input, 101 local request/result calls took
3.08 ms median and 4.46 ms maximum during simulation. This excludes
passage extraction and physical navigation. Grid centres introduce
up to 3.54 cm of point quantization at 5 cm resolution. Four-connected
steps favor one axis on ties and can overestimate diagonal travel by
up to a factor of √2 in open space. A valid detour may still predict
the wrong turn.

A failed or unsafe request used to repeat each second. Thirteen
equivalent ticks now yield one attempt, with a second on expansion.
The search explores alternative connections before returning
`disconnected`. A failed frontier can use Lookout to approach on
known floor behind the trail with the configured separation. Without
a supported view the robot holds. The report separates the path
result from the control decision. Rejected navigation goals stay
retired. The capture, deadline, braking margin and operator priority
are unchanged.

The recorded-grid regression, sealed and narrow crossings, U detours,
unseen and occupied obstacles, changed and unchanged failures and
fallback tests complement the existing junction, scan, late-result
and cancellation tests. All 139 focused tests and five EO checks
passed.

### Planning trials

Both series started at `39d49993c8c5e213ce334806ea0a2b26f40ff9a3`.
The first (`part2`) used source diff
`bbdeee772231334e74a6804eb6711b66cbba987e0953800611ee73385a824788`.
The second (`aim`) used
`a1d526d3dd33c5cd2ff1715694c3f5005f1acfcf72937f27aa1305260243a570`.
Each diff was captured before launch in all six directories.

The first version prioritized the nearest frontier beyond 10 cm.
In the growing double it requested 16 paths with one distinct result
as secondary candidates changed. It continued to point toward a side
boundary. In the complete single it reached its stand-off facing east
while the target was north. We added two failing tests, then ranked
frontier points by forward progress along the observed track and aimed
the camera at an exhausted passage endpoint when the sightline is
known clear. This changes heading only. The second version restored
both complete-map recoveries.

Requests, distinct paths and accepted paths are per trial. Coverage
counts complete 100 ms bins after the 0.5 s freshness limit. Early
turns satisfy the existing geometric check before target passage.
Travel is in metres during loss. Errors are in metres. Latency ends
at Follow resumption. No trial below had a contact.

| Series | Mode | Bends | Result | Latency s | Travel | Requests / distinct / accepted | Median / max | Bins | Turns / early |
|---|---|---:|---|---:|---:|---|---|---|---|
| part2 | full | 1 | failed | — | 1.708 | 2 / 1 / 2 | 0.031 / 0.453 | 155 / 155 | 1 / 1 |
| part2 | full | 2 | passed | 12.196 | 0.835 | 1 / 1 / 1 | 0.524 / 1.271 | 115 / 116 | 1 / 1 |
| part2 | connected | 1 | failed | — | 1.106 | 3 / 1 / 3 | 1.156 / 1.166 | 154 / 155 | 0 / 0 |
| part2 | connected | 2 | passed | 12.128 | 1.093 | 16 / 1 / 16 | 0.880 / 1.459 | 115 / 115 | 0 / 0 |
| part2 | live | 1 | failed | — | 0.089 | 1 / 1 / 1 | 0.584 / 0.586 | 154 / 155 | 0 / 0 |
| part2 | live | 2 | passed | 13.128 | 0.061 | 1 / 1 / 1 | 0.456 / 0.954 | 124 / 125 | 0 / 0 |
| aim | full | 1 | passed | 14.528 | 1.889 | 1 / 1 / 1 | 0.039 / 0.451 | 139 / 139 | 1 / 1 |
| aim | full | 2 | passed | 12.128 | 0.835 | 1 / 1 / 1 | 0.533 / 1.271 | 115 / 115 | 1 / 1 |
| aim | connected | 1 | failed | — | 1.091 | 3 / 1 / 3 | 1.153 / 1.165 | 155 / 155 | 0 / 0 |
| aim | connected | 2 | passed | 12.128 | 0.990 | 8 / 6 / 8 | 0.719 / 1.238 | 115 / 115 | 1 / 1 |
| aim | live | 1 | failed | — | 0.748 | 5 / 5 / 5 | 0.556 / 0.558 | 142 / 155 | 1 / 0 |
| aim | live | 2 | passed | 12.728 | 0.207 | 0 / 0 / 0 | — / — | 0 / 121 | 0 / 0 |

No returned target path was rejected in these series. In the second
series the connected double incorporated the first turn at 4.730 s
before the cube turned at 7.012 s. The second vertex remained unknown.
The live single traveled 0.389 m under forecast directives but expired.
Live double recovered without a forecast. An available path is still
conditional on the sighting margin and the observed map.

## 3. What the map clock proves

The baseline RTAB-Map grid reached Predictive through `/map`.
Charted retained the source stamp, transformed measured odometry
footprints and published at 2 Hz to `/home/map`. The Home static and
inflation layers updated at 2 Hz and published at nominally 1 Hz.
The previous ComputePathToPose client could ask for a path and
validate it against a newer raw grid while the server still had the
previous costs. It bound validation to the grid at request time.
Topic delivery is separate from costmap incorporation.

![Baseline simulation timestamps from grid to validation](results/handoff.png)

Times are relative to the 1.440 s simulation start. The preceding
source at 3.864 s arrived at 3.960 and Home received it at 4.060.
The next source at 4.408 arrived at 4.480. The 4.490 request was
logged at 4.500. The first terminal report and Home receipt both
occurred at 4.560. The second request returned a path at 5.560.
Validation rejected it at 5.660, before the recorder received the
5.660-stamped cost update at 5.680. The published start cost changed
from 99 to 0. No recording captured the exact historical processing
instant inside the planner.

### Isolated replays

At `b3ab92695082c7de82f2efbdd181b27490142015` we loaded each revision
alone into a fresh Home planner with the original configuration.
We waited for its costmap, then sampled `GetCostmap` immediately
before the action and after its result. Both samples agreed in each
case. The goal cost was always zero. The internal inscribed cost 253
corresponds to published cost 99.

| Recording and input receipt s | Size | Start cell | Internal start | NavFn result | Current target replay on corresponding raw grid |
|---|---|---|---:|---|---|
| 0a04745 raw 0 | 75 × 46 | 41,22 | 0 | Exact 31 points | 18 points to its own frontier |
| 0a04745 raw 2.860 | 75 × 47 | 41,23 | 253 | Abort | 22 points in the passage |
| Baseline Home 4.060 | 75 × 48 | 41,23 | 253 | Abort | Observation only, start margin blocked |
| Baseline Home 4.560 | 75 × 48 | 41,23 | 0 | Exact 36 points, outside arm | 31 validated points |

The older archive lacks Home messages. Its raw origin moved south by
one cell. The recent pair had identical geometry. A resize is therefore
unnecessary to reproduce the failure. The robot's inflation can also
exclude a location that has the smaller target margin. The replays
demonstrate a revision-sensitive failure and the opportunity for a race.
They cannot prove which snapshot the original server read.

### Revision handling

The target walk now consumes the same grid object as passage selection
and validation. It has no asynchronous NavFn result to wait for.
Waiting for the next costmap notification would neither identify its
source nor protect against intervening revisions. A synchronous
endpoint check and the original ticket and deadline suffice. The
physical robot retains its independent inflation, planner and stop
checks. There is no guarantee of lockstep publishing on the two topics.

Two additional regressions exposed actual stale inputs. Charted could
replace stamp 9 with delayed stamp 8. It now rejects older stamps as
the predictive map subscriber already did. A 2 mm correction across
a cell edge could also reuse the old target origin. Reuse now requires
the same start cell. Equivalent failed inputs stay retired across
irrelevant changes to the grid. A changed passage or safety mask
allows a new attempt. `map_ns` records the source used for the current
decision and revalidation. A retained successful path is checked again
on changed geometry. All 150 focused tests passed, including map size,
origin, resolution, occupied/free transitions, delayed responses,
reacquisition, STOP and deadline checks. All five EO checks passed.

The staged replay and fresh live single used the preceding commit plus
diff `53e659c3c99ee9761b1a6e16108213beb86a5770c0df5bf111bc2c768984b3fb`.
In the fresh trial the source at 2.788 s reached the recorder at
2.840. Predictive validated one path at 3.040 on exactly that source
(4.148 s absolute). Home received it at 3.140 and a compatible
costmap arrived at 4.560. The old race cannot invalidate that target
request. The path passed the turn check before 6.978 s but provided
no reachable stand-off. All 154 forecast directives held position.
Coverage was 154/155, median error 0.899 m and maximum 0.900 m.
The robot traveled 0.065 m during loss and timed out without contact.
The failure was downstream of planning.

## 4. Integrated results

All eight controlled trials and three physical controls used
`2ab50649952dd73ad8fdc84b905866fe66469f80` with empty source diffs.
Each condition ran once. All controlled outages met their fixture
requirements. No controlled run recorded a contact.

### Before and after

Travel and errors are in metres. A dash means no estimate. The two
scan rows compare against the original camera-only control, so they
include a change of sensing. The full, camera-only and live rows
compare like configurations. The baseline report remains unchanged.

| Map | Bends | Baseline → final recovery | Travel | Median forecast error | Final max | Baseline → final coverage |
|---|---:|---|---|---|---:|---|
| Full | 1 | Pass → pass | 1.637 → 1.891 | 0.106 → 0.038 | 0.441 | 124/126 → 139/139 |
| Full | 2 | Pass → pass | 1.403 → 0.846 | 0.620 → 0.529 | 1.271 | 114/115 → 115/115 |
| Camera | 1 | Fail → fail | <0.001 → <0.001 | — → — | — | 0/155 → 0/155 |
| Camera | 2 | Fail → fail | <0.001 → <0.001 | — → — | — | 0/133 → 0/129 |
| Initial scan | 1 | Fail → fail | <0.001 → 1.111 | — → 1.156 | 1.166 | 0/155 → 155/155 |
| Initial scan | 2 | Fail → pass | <0.001 → 1.028 | — → 0.703 | 1.235 | 0/133 → 116/116 |
| Live | 1 | Fail → fail | 0.327 → 1.140 | — → 0.706 | 0.820 | 0/155 → 139/155 |
| Live | 2 | Pass → pass | 0.321 → 0.297 | — → — | — | 0/122 → 0/118 |

| Map / bends | Last / fresh / Follow s | Latency s | Expired | Under prediction m | Forecast reports | Requests / distinct / validated | Views | Navigation cancellations | Stand-off error m |
|---|---|---:|---|---:|---:|---|---:|---:|---:|
| Full 1 | 2.340 / 16.824 / 16.900 | 14.560 | No | 1.770 | 195 | 1 / 1 / 1 | 0 | 9 | 0.793 |
| Full 2 | 2.380 / 14.416 / 14.540 | 12.160 | No | 0.706 | 161 | 1 / 1 / 1 | 0 | 11 | 1.047 |
| Camera 1 | 2.352 / — / — | — | Yes | 0 | 0 | 0 / 0 / 0 | 0 | 0 | 1.996 |
| Camera 2 | 2.332 / 15.796 / — | — | No | 0 | 0 | 0 / 0 / 0 | 0 | 0 | 1.887 |
| Initial scan 1 | 2.332 / — / — | — | Yes | 1.042 | 216 | 3 / 1 / 3 | 0 | 2 | 0.874 |
| Initial scan 2 | 2.352 / 14.456 / 14.580 | 12.228 | No | 0.897 | 162 | 12 / 8 / 12 | 0 | 7 | 0.938 |
| Live 1 | 2.340 / — / — | — | Yes | 0.777 | 156 | 15 / 15 / 15 | 1 | 10 | 0.802 |
| Live 2 | 2.388 / 14.764 / 14.880 | 12.492 | No | 0 | 0 | 0 / 0 / 0 | 2 | 4 | 1.418 |

![Final grids and trajectories through the end of each loss](results/final-comparison.png)

Each panel stops at fresh return or the deadline. The background is
the available map at that time. The red target track is independent
evaluation truth. The dashed line is the last accepted target path.
Earlier estimates can differ as the map changes. White is known
floor. For the six original trials see the
[baseline snapshots](predictive_map_comparison.md).

### Map availability

| Map / bends | Initial reach | Revisions | New free | Median Home lag s | Compatible cost updates / median lag s |
|---|---:|---:|---:|---:|---|
| Full 1 / 2 | 1607 / 2087 | 1 each | 0 | — | — |
| Camera 1 / 2 | 0 / 0 | 1 each | 0 | — | — |
| Initial scan 1 | 1147 | 37 | 76 | 0.240 | 8 / 0.540 |
| Initial scan 2 | 1186 | 55 | 546 | 0.240 | 12 / 0.580 |
| Live 1 | 682 | 19 | 309 | 0.200 | 9 / 0.560 |
| Live 2 | 702 | 23 | 756 | 0.280 | 12 / 0.600 |

Home received matching masked grids in both partial modes. The
recorded partial maps retained prior observations. No cell still
unknown at the end appeared free on the costmap. Both initial-scan
runs acquired ID 0, started Follow at 0.060 and 0.080 s respectively
and traveled about 0.042 m before loss. Between loss and its end,
free cells increased from 1157 to 1223 and from 1202 to 1598.
The larger full-trial counts include travel after return.

![Camera-only and connected double bend at capture and return](results/growth-comparison.png)

### What passed

- **Full.** Both recovered with validated travel. The first turn
  appeared at 2.900 and 2.940 s before crossings at 6.982 and
  7.024 s. The second turn failed the geometry test even on a
  complete map. Double-bend maximum error increased from 1.235 to
  1.271 m despite lower median error. Single recovery took 1.368 s
  longer than the baseline. Double travel decreased by 0.557 m.
- **Growing ideal.** The camera-only robot stayed disconnected.
  Adding the initial scan enabled forecasts and motion in both cases.
  In the single, the chosen frontier led south while the cube went
  north. The endpoint exhausted, the navigation goal retired and the
  robot held. In the double, a path showed the first turn at 3.190 s
  before the 6.984 s crossing. The first vertex was already mapped.
  The second remained unknown at return. The robot entered the two
  outgoing legs only at 19.260 and 23.500 s, after reacquisition.
  The previously hidden bend criterion remains unmet.
- **Live.** The single had a missing interval from 2.840 to 4.440 s.
  All 15 requests returned distinct validated paths. A turn qualified
  at 4.460 s before 6.980 s. Later revisions shortened the prediction
  and the final reachable stand-off did not restore sight of ID 0.
  Two requests can share a grid stamp when localization changes.
  The double used two observation goals, then held with unknown
  continuation. The return had no forecast. These runs show no
  successful prediction-based live recovery. No issued target path
  was rejected. A rejected or retired robot goal is counted separately
  from an unsafe target path.

### Physical occlusion

The original MuJoCo walls interrupted detection without any relay
outage. All three fixtures were valid. Each expired at least once
and failed its overall gate. All had zero contacts, zero target
requests and zero validated forecast reports. No forecast errors
can be computed.

| Scenario | Loss | Last / fresh / Follow s | Travel m | Trial coverage | Result |
|---|---:|---|---:|---|---|
| partitioned | 1 | 0.940 / 13.724 / 13.860 | 2.223 | 0/277 | Observation recovery in 12.920 s |
| partitioned | 2 | 14.744 / — / — | 0.110 | same trial | Blocked, expired |
| late_partition | 1 | 2.436 / — / — | 2.342 | 0/155 | Observation only, expired |
| single_bend | 1 | 0.844 / 7.712 / — | 0.018 | 0/218 | Brief return, no Follow |
| single_bend | 2 | 8.120 / — / — | <0.001 | same trial | Unknown, expired |

![First physical loss in each fixture](results/physical-comparison.png)

In partitioned, both vertices became known at 15.380 s, after the
first return. In late_partition they became known at 18.320 and
18.020 s, long after the target turned and just before expiry.
Both trials used six observation poses. In single_bend the map
never grew, and no viewpoint was selected. The physical run shell
reported interruption on shutdown. All three validators wrote complete
samples, outcomes, summaries and reports. An attempted single_bend
restart refused the existing output directory before launching.

### Limits and next step

The old rejection loop and secondary costmap dependency are removed
from target planning. Neither change supplies missing geometry. The
blocked start in the recent replay was a clearance problem. The
13 baseline unsafe returns were a passage mismatch. The physical
failures arose before a supported target path was available. There
was no observed rejection for an obsolete target result in the final
matrix. Motion estimation was sufficient to issue forecasts in the
connected runs, but projecting speed along the wrong frontier can
sustain a large error in every bin. The measurements do not separate
velocity error from route error.

On the six unchanged configurations, recovery stayed at 3/6. With
the scan replacing camera-only, it reached 4/6. The added sensor is
an experimental assumption. The complete eight-run matrix includes
both partial configurations and passed 4/8. One run per condition
and the varying live results preclude a reliability claim.

Keep #289 open. First compare candidate viewing directions at the
last safe stand-off by how much unseen passage they expose. Test
whether that brings a previously hidden vertex into the map before
return, with the same clearance and deadline. Then evaluate turn
geometry and repeated physical losses across several runs. Progress
through consecutive hidden bends has yet to be demonstrated.

### Quality checks

The development container built all four packages. All 1,608 pytest
tests passed. Colcon reported 1,406 checks, zero failures, errors or
skips. The result scanner encountered the pre-existing dangling
`build/robocell_sim/launch/follow_slam.launch.xml` symlink. Rescanning
only this run's CTest and xUnit outputs returned the same count
without a warning. All five EO checks passed with the read-only
pytest-eo 0.7.0 environment from the integration checkout.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=91 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  python -m colcon test --packages-up-to robocell_sim
  python -m colcon test-result --verbose
  python -m pytest src docs -q --tb=short
'
docker compose run --rm -T \
  -v /home/raul/code/robocell-integration-276-285/.venv-eo:/ws/.venv-eo:ro \
  dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  export MYPYPATH=/ws/typings
  .venv-eo/bin/python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 \
    -o python_files= -q --tb=short
'
```

## Reproduction

The first, second and third implementation commits are
[39d4999](https://github.com/RaulIQ/robocell/commit/39d49993c8c5e213ce334806ea0a2b26f40ff9a3),
[b3ab926](https://github.com/RaulIQ/robocell/commit/b3ab92695082c7de82f2efbdd181b27490142015)
and [2ab5064](https://github.com/RaulIQ/robocell/commit/2ab50649952dd73ad8fdc84b905866fe66469f80).
Use the last for the integrated matrix. A fresh launch and database
per call isolate trials. In the first two commits run only the
corresponding modes. The original, superseded `part2` version is
preserved as `source.diff` against the first commit in its local run
directories. Never reuse an evidence directory.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=89 dev bash -ec '
  python -m colcon build --packages-up-to robocell_sim
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  root=$(mktemp -d log/289-repeat.XXXXXX)
  echo "$root"
  for mode in full partial connected live
  do
    flags=()
    case "$mode" in
      full) flags=(--full-map) ;;
      partial) flags=(--partial-map) ;;
      connected) flags=(--partial-map --initial-scan) ;;
    esac
    for scenario in single_bend_outage double_bend_outage
    do
      python -m docs.following.validate --scenario "$scenario" --predictive \
        "${flags[@]}" --seed 284 --domain 89 \
        --output "$root/final/$mode/$scenario" || echo "Check $mode $scenario"
    done
  done
  for scenario in partitioned late_partition single_bend
  do
    python -m docs.following.validate --scenario "$scenario" --predictive \
      --seed 284 --domain 89 --output "$root/physical/live/$scenario" \
      || echo "Check $scenario"
  done
  python -m docs.following.map_comparison "$root/final"
  python - "$root" <<"PY"
import sys
from pathlib import Path
from docs.following.comparison import metrics
from docs.following.map_comparison import plot
from docs.following.scenarios import (
    double_bend_outage, late_partition, single_bend, single_bend_outage, trials
)
cases = (*trials(), single_bend(), late_partition(), single_bend_outage(), double_bend_outage())
root = Path(sys.argv[1])
for file in sorted(root.rglob("outcome.json")):
    folder = file.parent
    scenario = next(s for s in cases if s.name == folder.name)
    print(folder, metrics(scenario, folder))
    if folder.parts[-3] == "connected":
        plot(folder, scenario, root / f"connected-{folder.name}.png")
PY
'
```

The controlled trials retain [the original protocol](protocol.md) and
[baseline fixtures](predictive_map_comparison.md). Seed 284, robot,
camera, speeds and trajectories are unchanged. The relay withholds
ID 0 captures from 2.4 s until 10.4 or 14.4 s. The camera still maps.
The physical trials have no delivery mask. Static grids use wheel and
gyro odometry. Live uses the standard SLAM and visual fusion profile.
The deadline is 16 s from the capture. The stand-off is 1 m.
Only offline evaluation uses the recorded target truth.

### Evidence and scoring

The [measurements](results/measurements.csv) cover every stage.
[Intervals](results/intervals.csv) contain missing forecast windows
and the times of distinct grid changes, Home receipts and costmap
publications. `path_revisions` counts distinct source stamps on
forecast reports where recorded. Republishing unchanged geometry
can advance the stamp. For multiple losses, coverage, errors,
expiration count, cancellations and map counts are trial totals
repeated on each row. Travel and timestamps refer to each loss. Times are seconds relative to scenario start. A dash
or empty field means unavailable. Raw traces and auxiliary analysis
scripts remain local under `log/289/improvements/`. Each run lives at
`<stage>/<mode>/<scenario>/<scenario>/`, with revision and source
diff in its parent. The historical inputs remain under
`log/289/comparison/` and `log/289/0a04745/`.

In the original workspace the following commands replay the stored
inputs, including the additional initial-scan mode. The local scripts
read the original recordings and write only derived files under
`improvements`. The isolated NavFn actions use a separate ROS domain.

```bash
docker compose run --rm -T -e ROS_DOMAIN_ID=94 dev bash -ec '
  source install/setup.bash
  export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
  r=log/289/improvements
  python "$r/replay.py"
  python "$r/sync.py"
  python "$r/figure.py"
  for stage in part1 part2 aim sync final physical
  do
    python "$r/stats.py" "$r/$stage"
    python "$r/timings.py" "$r/$stage"
  done
  python "$r/tables.py"
  python "$r/intervals.py" part1 part2 aim sync final physical
  python "$r/panels.py" final growth physical
'
```

- [Comparison](comparison.py) aligns the forecast with odometry and
  robot truth, measures the last estimate per complete bin, and tests
  two directed legs within 35 cm of the vertex. A prediction at an
  exhausted endpoint still counts for coverage. The median absolute
  error in along-route separation measures following distance.
- Travel sums adjacent robot samples from capture until fresh return
  or expiry. The prediction subset counts segments starting between
  consecutive recovery reports at most 250 ms apart while the earlier
  directive contained a forecast and requested travel. This proxy can
  include coasting and excludes movement under observation commands.
- Requests count unique owner, capture and sequence tuples. Validated
  paths count successful tickets. Forecasts count reports. Distinct
  paths compare complete coordinate sequences. Views count distinct
  observation goals. Cancellations count terminal navigation UUIDs
  with status 5 over the whole run, including ordinary Follow.
- Connectivity counts the first four-connected free component at
  spawn. Map revisions are distinct geometry and data combinations.
  New free cells are the union of free centres beyond the first grid,
  rounded to half-cell coordinates in the map frame. A live origin
  correction can change that count.
- For each distinct change after startup we match the source stamp
  at Home, then the first subsequent published costmap compatible
  with Home dimensions, origin, resolution and lethal cells. A match
  also requires no hidden cell becoming free and no free cell becoming
  unknown. Lag is measured between recorder receipts. Coalesced changes
  can be missed and inflation can hide differences. These observable
  delays do not identify the internal processing time. Static maps
  have no post-start change to match.
