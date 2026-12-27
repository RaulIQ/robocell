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
