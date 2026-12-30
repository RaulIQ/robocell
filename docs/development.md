# Development

## Package installation

The [dependency groups](../pyproject.toml) pin source revisions. Docker
installs `workshop` with Core and Algorithms. The image provides NumPy
and OpenCV for perception. The optional `gym` group adds Bench with
Gymnasium. The `benchmark` group installs Bench without Gymnasium.
The `transfer` group adds Lite for v1 replay.
On a host with the same ROS Jazzy and MuJoCo dependencies, run
`python -m pip install --group workshop --group dev` before colcon.

For offline validation, build wheels at the pinned commits and place
them with their dependencies in a wheel directory. Install
`robocell-core robocell-algorithms` with
`python -m pip install --no-index --find-links "$WHEELS"` before colcon.
Use the same options with `'robocell-bench[gym]'` and `robocell-lite`
for the optional groups. A fresh installation without either optional
package must still run the workshop.

## Development environment

Run Codex or Claude Code from the repository checkout on the host. Build the
development image and run project commands through Docker Compose:

```console
docker compose build dev
docker compose run --rm dev python -m colcon build --packages-up-to robocell_sim
docker compose run --rm dev bash -c 'source install/setup.bash && python -m pytest src docs'
```

Compose mounts the checkout at `/ws`, so the container sees edits made on
the host. If you have an existing VS Code dev container, use
**Dev Containers: Rebuild and Reopen in Container** to apply the new
configuration. Review and trust the project hooks in your host checkout.
The shared EO gate uses a dedicated Python environment on the host. Set it
up from the repository root. With ROS 2 Jazzy on Ubuntu 24.04, use Python 3.12:

```console
source /opt/ros/jazzy/setup.bash
python3.12 -m venv --system-site-packages .venv-eo
.venv-eo/bin/python -m pip install --upgrade pip
.venv-eo/bin/python -m pip install --group workshop --group transfer --group eo
eo_site=$(.venv-eo/bin/python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
printf '%s\n' "$PWD/typings" > "$eo_site/robocell-typings.pth"
```

If you already have `.venv-eo`, rerun
`.venv-eo/bin/python -m pip install --group workshop --group transfer --group eo` to upgrade to pytest-eo 0.7.0.
After edits and before stopping, Codex and Claude Code audit the simulator package.
The hook shows up to 120 findings, starting with EO violations in changed
Python files. Run the command below to see the complete report.

Install the Python runtime dependencies listed in the
[Dockerfile](../docker/Dockerfile) in the host environment. The stubs in
`typings` describe the ROS messages and Jazzy APIs used by the project.
The partial `rclpy` stubs rely on the installed ROS package for the remaining
modules. With ROS still sourced, run the checks from the repository root.

```console
.venv-eo/bin/python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 -o python_files= -q --tb=short
```

## Tests

Build first so the scan tests can start the compiled `slam_scan` relay.
Run these commands in the development container.

```console
python -m colcon build --packages-up-to robocell_sim
source install/setup.bash
python -m colcon test --packages-up-to robocell_sim
python -m colcon test-result --verbose
python -m pytest src docs
```

## Layout

The `robocell_sim` package splits into four worlds. Each world keeps all its
interfaces in one `interfaces` folder and sorts its `implementations` into one
folder per device or subject:

| Package    | Role                                       | Implementations                                        |
| ---------- | ------------------------------------------ | ------------------------------------------------------ |
| `hardware` | stands in for the real TurtleBot3          | `physics`, `imu`, `motor`, `wheels`, `camera` |
| `robot`    | would run on a real TurtleBot3 under ROS 2 | `drive`, `command`, `odometry`, `imu` |
| `display`  | stands in for RViz and a web console       | `route`, `camera`, `control`          |
| `ros`      | carries the simulation to ROS 2            | `wiring`, `clock`, `pose`, `wheels`, `camera` |

For example, the `Imu` interface lives in `hardware/interfaces`, while
`hardware/implementations/imu` holds `Sensed`, which reads it from MuJoCo, and
`Sampled`, which publishes simulated IMU measurements over ROS 2.

Nothing under `robot` imports MuJoCo, and a test keeps it that way. Only `ros`
imports ROS message types, so the other worlds test without them; ROS
generates its message modules without types, so `ros` alone suppresses those
type checks, line by line for mypy and by folder for Pylance.
`main.py` wires objects from all four worlds together.

## Migrated Python imports

Use the following imports for code that previously relied on internal
Sim modules. The workshop launch files and ROS entry points stay in Sim.

| Former module under `robocell_sim` | Owner |
| --- | --- |
| `episode` | `robocell_core.episode` |
| `play` | `robocell_bench.play` |
| `robot.interfaces` modules clock, estimating, forecasting, passages, predicting, recovering, searching, seeking and space | Same module names under `robocell_core` |
| Other following and detection interfaces | `robocell_algorithms.interfaces` |
| `robot.implementations.following`, `robot.implementations.detection` | `robocell_algorithms.following`, `robocell_algorithms.detection` |
| `ros.implementations.pose.unreachable` | `robocell_algorithms.unreachable` |
| `lite.Lite`, `ros.implementations.latest.Latest` | Compatibility imports from `robocell_algorithms.lite` and `robocell_algorithms.latest` |

`approached.py` composes `Session(Search(timeout))` with odometry and
map adapters. Enable `slam:=true predictive:=true` for prediction.
The ROS and headless adapters both use `robocell_algorithms.following.route.Route`
for cell selection and clearance. The ROS adapter translates TF and
occupancy messages into a Core
snapshot and delegates planning requests to NavFn. Sim retains manual
priority, cancellation, STOP, contact protection and the drive watchdog.

## Recovery-v0 checks

Run the [shared client and contract tests](recovery.md) in the development
container. Test without the optional packages first. The package audit
needs the typed Lite dependency for the existing transfer code. CI installs
the pinned `transfer` group.
The Recovery-v0 backend runs without Lite. Verify it first. Then install
Lite 0.2 for the optional policy and ROS replay tests. Both consume the
version 1 recording format. Older Python record fields have been replaced
with detached snapshots.

```sh
python -m pip install --group gym --group eo
export RECOVERY_ID=robocell_sim.environment:RoboCell-Recovery-v0
python -m pytest -q tests/test_boundary.py tests/test_environment.py::TestRecovery
adapter=src/robocell_sim/robocell_sim/environment.py
ruff check "$adapter" examples/recovery.py tests/test_environment.py
ruff format --check "$adapter" examples/recovery.py tests/test_environment.py
mypy --strict "$adapter" examples/recovery.py tests/test_environment.py
python -m pip install --group transfer
python -m pytest -q src/robocell_sim/test/test_lite.py src/robocell_sim/test/test_lite_replay.py docs/following/transfer
python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 -o python_files= -q --tb=short
```

The EO gate checks `src/robocell_sim/robocell_sim`. Its only exemption
is the external Gymnasium entry point checked above. Tests, research
scripts, examples, ROS launch files and packaging are outside that package.
CI still builds the ROS packages and runs the workshop, research and
Gymnasium tests. The boundary tests enforce the scope and import direction.
