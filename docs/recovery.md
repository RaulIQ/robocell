# Recovery-v0

The same [client](../examples/recovery.py) drives at 0.04 m/s with zero
yaw rate in either simulator. The target moves behind a corner and back.
This exercises a shared interface and an observation-based success rule.
It cannot establish that the policy caused recovery or that a result transfers.

Both entry points construct `robocell_bench.environment.Recovery` with
a backend implementing `robocell_core.episode.Plant`. Sim supplies
`robocell_sim.corner.Bend`. Bench validates actions, builds the public
observation, computes reward and ends the trial. The trial sends no
commands to the interactive workshop.

Bench 0.1.1 supplies the CSV client and the shared contract suite in
`robocell_bench_checks`. Sim selects the backend. Its local corner tests
check odometry, sensor delivery and contact protection. Use the pinned
`gym` group in the development container for the client and the suite.

## Run one episode

From the Lite checkout with Python 3.12 or later:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-gym.txt -e '.[gym,dev]'
export RECOVERY_ID=robocell_lite.environment:RoboCellLite-Recovery-v0
```

For RoboCell, use its development image with ROS 2 Jazzy and MuJoCo.
From that checkout, build once and open a shell:

```sh
docker compose build dev
docker compose run --rm dev bash
```

Inside the container:

```sh
python -m pip install --group gym
python -m colcon build --packages-up-to robocell_sim
source install/setup.bash
export RECOVERY_ID=robocell_sim.environment:RoboCell-Recovery-v0
```

Run these commands in the selected environment. The module before the colon
registers the environment on demand. Only the ID changes between runs.

```sh
python examples/recovery.py "$RECOVERY_ID"
python examples/recovery.py "$RECOVERY_ID" --limit 32
python examples/recovery.py "$RECOVERY_ID" --swap
python -m pytest -q tests/test_environment.py::TestRecovery
```

The client writes a CSV row for every step. For a single sampled action:

```python
import os
import gymnasium as gym

with gym.make(os.environ["RECOVERY_ID"]) as env:
    view, info = env.reset(seed=284)
    env.action_space.seed(284)
    action = env.action_space.sample()
    view, reward, terminated, truncated, info = env.step(action)
```

## Episode

The robot starts at (0, 0) facing +x. Marker 0 starts at (2, 0), moves
along +y at 0.25 m/s for 3.2 s, reverses for 3.2 s and stops.
Two wall segments meet at (1, 0.24), extending to (−1, 0.24) and (1, 2).
These nominal inputs belong to the experiment specification. The API gives
the policy only the measurements and flags below.

`reset(seed=284, options={})` starts a fresh episode at time zero with
new motion, sensor, map and scoring state. Changing the seed alone does
not randomize the script. `limit` is an integer from 1 to 80 steps,
default 80. `swap` is a boolean, default false. If true, the target displays
ID 1 from 3.2 s onward. Unknown options and invalid values raise `ValueError`.

Each `step` requests a signed body velocity for 0.1 s of simulated time.
Supply a NumPy `float32` array of shape `(2,)`. The first component is forward
speed in [−0.22, 0.22] m/s. The second is counterclockwise yaw rate in
[−0.8, 0.8] rad/s. Wrong shapes or dtypes, nonfinite values and commands
outside these inclusive bounds raise `ValueError` before motion.
Drive limits and contacts can reduce the velocity. RoboCell advances
50 physics steps of 2 ms per action and integrates wheel feedback every
20 ms. Command age follows physics time during the trial. The ordinary
workshop retains its wall-clock watchdog. Missing feedback has a bounded wait. A velocity action sets no
Nav2 goal. Lite advances one virtual tick.

## Observation dictionary

Positions use metres in the initial world frame. World +y points left
from the starting heading. Yaw is measured counterclockwise from +x.

| Key | NumPy dtype | Shape | Meaning and range |
| --- | --- | --- | --- |
| `time` | float32 | (1,) | Simulation seconds in [0, 8] |
| `pose` | float32 | (3,) | Estimated x and y in [−10, 10], yaw in [−π, π] radians |
| `map` | int8 | (80, 80) | Observed occupancy, −1 unknown, 0 free, 100 occupied |
| `frame` | int8 | (1,) | 0 no new frame, 1 sampled miss, 2 fresh detection |
| `age` | float32 | (1,) | Seconds since capture of the latest delivered frame in [0, 8], −1 before any delivery |
| `id` | int32 | (1,) | 0 or 1 on detection, −1 otherwise |
| `position` | float32 | (2,) | Detected world x and y in [−10, 10], both zero without a detection |

The camera samples at 5 Hz starting at reset. This task delivers frames
immediately. A tick between frames has no fresh ID or position. A miss
updates age without revealing the cause. The grid has 0.1 m cells with
lower-left origin (−4, −4). Index by row along +y then column along +x.
Only delivered depth updates the initially unknown map. Lite uses exact
localization and noiseless samples. RoboCell estimates pose from encoders
and marker position from rendered RGB and depth. The public data omits
hidden target poses, planned motion and unseen geometry.

## Reward and end conditions

The three `info` booleans start false.

1. `lost` stays true after two consecutive sampled frames without ID 0
   following an initial sighting of ID 0. Ticks without frames do not count.
2. `recovered` stays true on and after the first subsequent detection of
   ID 0. That step earns 1. Every other step earns 0.
3. `following` becomes true on a later fresh ID 0 detection when the
   estimated robot position has closed at least 0.003 m toward the
   position measured at reacquisition. A sampled miss or a different
   ID resets that reference. Movement while blind cannot earn following
   and the reward cannot repeat. This measures approach to a fixed
   point. It cannot certify sustained tracking or acceptance by Nav2.

`terminated` means following. `truncated` means the step limit was reached
without following. A stationary robot can earn a recovery reward and still
time out. Reset after either flag. A mid-episode reset discards the old run.
`close()` releases resources and can be repeated. The context manager calls
it on exit. Existing scientific scoring and replay remain separate. The
reward carries no hidden ground truth.

## Reproducibility

Use seed 284 for both episodes. The shared test compares corresponding
samples up to the shorter run, with identical outcomes. Allow 1 µs in time
for float32 representation, 0.005 m per pose axis and 0.01 rad in heading
(about 0.02 m lateral error at 2 m). For simultaneous ID 0 observations
allow 0.05 m, half a grid cell, in marker position. Permit one camera period
(0.2 s) in event timing. These are repeatability checks within a simulator.
The two models use different optics, dynamics and localization.

With Lite the fixed client confirms loss at 2.4 s, recovers ID 0 at 4.2 s
and approaches at 4.4 s. A 32-step run truncates at 3.2 s with no reward.
With `--swap` it sees ID 1 at 4.2 s and truncates at 8 s with no reward.

With RoboCell the same policy confirms loss at 2.2 s, recovers ID 0
at 4.4 s and approaches at 4.6 s. The short episode truncates at 3.2 s.
The alternate marker appears at 4.4 s and the episode truncates at 8 s.
Neither timeout earns a reward. Only the two configured marker codes
are accepted. Other decoded IDs count as sampled misses.

The RoboCell trial owns a private ROS context, clock and wheel topics.
It applies the sole velocity request through the bounded direct drive.
Contact latches STOP. Reset tears down the context and rebuilds the
model, odometry and map. The workshop's Follow, Search and manual inputs
do not share the trial's endpoints. The approach flag measures motion
in this trial, not a workshop mode switch.
