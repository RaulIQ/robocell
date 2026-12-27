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
