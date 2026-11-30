# Dynamic ArUco following

The suite validates the production RGB-D, ArUco, approach-goal and
Nav2/MPPI chain in MuJoCo without SLAM. It starts following only after the
motor is enabled, Nav2 is ready and one second of navigation scans has
arrived. Scenario time starts after prop command discovery, and every run
has simulation and wall-clock bounds. Ground truth is used only for
metrics, never for robot control.

## Acceptance

The limits are fixed in `scenarios.py` before the run:

| Check | Limit |
| --- | --- |
| Robot contacts | 0 in every scenario |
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

Seed 174, one deterministic run per scenario:

| Scenario | Contacts | Distance, m | Reaction, s | Stop, s | Recovery, s | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| moving_stop | 0 | 1.159 | — | — | — | PASS |
| crossing_obstacle | 0 | — | 0.000 | — | — | PASS |
| loss_recovery | 0 | — | — | 0.130 | 0.702 | PASS |
| unreachable | 0 | — | — | — | — | PASS |

All four scenarios passed. The zero reaction means braking had already
started when the obstacle entered the measured corridor. The stopped robot
in `loss_recovery` also accounts for the short stopping interval.

See the [machine-readable summary](results/summary.json),
[generated report](results/report.md),
[trajectories](results/trajectories.png),
[distance plot](results/moving_stop.png) and
[loss/recovery plot](results/loss_recovery.png). Raw commands, launch logs,
CSV samples and event timestamps remain in `log/follow-174` and are not
versioned.

## Reproduce

Build the development image and run the suite from the repository root:

```bash
docker compose build dev
docker run --rm \
  -v "$PWD:/ws" \
  --user ubuntu \
  --cap-add NET_ADMIN \
  --security-opt seccomp=unconfined \
  --device /dev/dri:/dev/dri \
  --group-add "$(getent group render | cut -d: -f3)" \
  -e MUJOCO_GL=egl \
  robocell-dev \
  unshare -Urn bash -c '
    ip link set up lo &&
    ip link add dev vcan0 type vcan &&
    ip link set up vcan0 &&
    source /opt/ros/jazzy/setup.bash &&
    source install/setup.bash &&
    export PYTHONPATH=/ws:/ws/src/robocell_sim:$PYTHONPATH &&
    python -m docs.following.validate --seed 174 --output log/follow-174
  '
```

The user and network namespaces are removed with the container. They do
not create `vcan0` on the host or require `sudo`. Select one scenario and a
fresh output directory with:

```bash
python -m docs.following.validate \
  --scenario loss_recovery --seed 174 --output log/follow-174-loss
```

Add `--show` to run that scenario with the MuJoCo viewer and RViz. The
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

The validation CAN profile allows a 1000 ms heartbeat timeout instead of
the normal 300 ms to bound scheduling stalls during full RGB-D and MPPI
processing. This remains an active watchdog, but these runs do not measure
hardware CAN latency or certify the normal timing profile.
