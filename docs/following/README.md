# Dynamic ArUco following

The suite validates the production RGB-D, ArUco, approach-goal and
Nav2/MPPI chain in MuJoCo without SLAM. It starts following only after the
wheel feedback is available, Nav2 is ready and one second of navigation scans has
arrived. Scenario time starts after prop command discovery, and every run
has simulation and wall-clock bounds. Ground truth is used only for
metrics, never for robot control.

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
`loss_recovery` occludes the target, removes the occluder and moves the
target again. `unreachable` moves the target through the east wall.

Distance is the median over 18–23 s. Reaction is the time to braking or a
significant course change, including a response already in progress within
the preceding two seconds. Stopping ends when physical speed is at most
0.02 m/s. Recovery ends when physical speed exceeds that threshold after
a fresh observation. The unreachable check requires a stopped robot at the
end; target loss is not required there.

## Results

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

## Map expansion

The `map_expansion` scenario runs for 40 seconds with depth-only sensing.
The scenario limits occupancy mapping to 2 m so the camera can
observe the cube before its approach point enters the map. The cube then
moves toward the robot. While the stand-off approach point is unknown, the approach node
offers a reachable frontier toward it. When a known free route connects
the robot to the stand-off point, ordinary following resumes. The scenario
requires map growth and evidence of both goal modes.

```bash
python -m docs.following.validate \
  --scenario map_expansion --seed 174 --output log/map-expansion-166
```

## Return home

The `home_return` scenario leaves the initial area for 12 seconds, requests
Home and gives the robot the rest of a 45-second run to return. It passes
only when the final position is within 0.25 m of the initial pose, the map
keeps growing and no contact occurs. Seed 174 returned within 0.131 m with
zero contacts and 1207 new known free cells.

```bash
python -m docs.following.validate \
  --scenario home_return --seed 174 --output log/home-return
```

The Home button uses the independent `HomePath` MPPI controller with target
scoring disabled. A dedicated behavior tree without `GoalUpdater` prevents
ArUco observations from replacing the home goal. A preliminary spin reveals
surrounding space before planning. See the [summary](results/home-return-summary.json),
[report](results/home-return-report.md),
[trajectory](results/home-return-trajectories.png) and
[final map](results/home-return-map.png).

## Collision recovery and Home

If Nav2 reports a recoverable Home planning failure, the robot can back up
once per Home request. Nav2 checks the retreat for collisions and sends the
command through the navigation velocity mux. The retreat is limited to 15 cm
at 0.06 m/s before the planner retries.

The `collision_home` scenario uses RTAB-Map with experimental recovery. It
maps the initial view, turns toward the low pallet and drives into it until
wheel odometry diverges from MuJoCo. It then reverses, turns back toward the
mapped view and waits for accepted matches before requesting Home. Recovery
loads the whole graph because the last odometry estimate cannot restrict the
search to nearby nodes. Sparse recovery views require 17 visual inliers.
Mapping resumes after two consistent corrections. The second observation
must add a new reference node. A scan match can confirm the last visual
reference even after an intervening inconsistent scan. The scenario
separately requires new free cells after mapping resumes. Ground
truth measures the error but never controls the robot or RTAB-Map.
The experimental recovery profile disables ICP refinement of neighboring
nodes so its wider search limits apply to matching against the map.
Each `match` in `localization.jsonl` records its recovery decision, current
`map_to_odom` correction and latest `map_error`; recovery transitions carry the
same evidence. The recovery node also writes structured JSON events for its
trigger, candidates, corrections, mode changes and timeout to `launch.log`.

```bash
python -m docs.following.validate \
  --scenario collision_home --seed 174 --output log/collision-home
```

The run passes only with physical pallet contact, at least 0.30 m of drift
during impact, a corrected map-pose error below 0.25 m before Home, new known
free cells and a final ground-truth position within 0.25 m of the start.
Seed 174 passed with 0.987 m impact drift, 0.0019 m corrected pose error,
1504 new known free cells and a 0.116 m Home error. RTAB-Map switched from
mapping to localization and back to mapping before the successful return.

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
and optionally `--no-recovery`. RTAB-Map modifies the selected database, so use
a copy for each experiment and keep a separate output directory.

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
