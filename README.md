# RoboCell

RoboCell is an experimental platform for trying out robotics algorithms and sensors in simulation. It runs a simulated TurtleBot3 Waffle Pi in MuJoCo and connects it to ROS 2.

The workshop installs [Core](https://github.com/robocell-org/robocell-core)
and [Algorithms](https://github.com/robocell-org/robocell-algorithms).
The optional Gymnasium entry point uses
[Bench](https://github.com/robocell-org/robocell-bench) for the shared task.
Only transfer and replay experiments need
[Lite](https://github.com/robocell-org/robocell-lite).
The [dependency groups](pyproject.toml) pin matching Git revisions.
Build the development image again after updating these revisions.

## Python experiments

Run the [Gymnasium recovery experiment](docs/recovery.md) in the development
container after building and sourcing the workspace.

```sh
python -m pip install --group gym
python examples/recovery.py robocell_sim.environment:RoboCell-Recovery-v0
```

The headless trial uses MuJoCo, wheel odometry and RGB-D observations.
It owns an isolated ROS graph and sends no goals to Nav2. The same client
also runs on RoboCell Lite with its environment ID. The normal workshop
does not require Gymnasium.

## Quick start

From the repository root, run the command below in a graphical session with
Docker Compose and `DISPLAY` set.

```console
docker compose up
```

Use the control panel to drive the robot or try **Follow cube**. Press Ctrl+C
to stop the simulation.

![The robot follows the cube, searches when it disappears behind the wall, and resumes following around the corner.](docs/following/cube-follow.gif)

MuJoCo replay of a ROS 2 run. [Corridor test and results](docs/following/README.md#follow-through-the-u-shaped-workshop-corridor)

- **Perception and mapping.** OpenCV and RealSense D415 depth locate the cube's
  ArUco marker. RTAB-Map runs RGB-D SLAM. An extended Kalman filter fuses
  wheel odometry, IMU readings and RGB-D velocity estimates.
- **Following.** Nav2 plans paths with NavFn. Regulated Pure Pursuit follows
  the cube's observed trail around bends, and MPPI handles direct approaches.
- **Reacquisition.** The robot picks a reachable viewpoint using the map and
  the cube's recent motion. It finds the marker again after 6.4 seconds.

## Documentation

- [Simulation setup and controls](docs/simulation.md)
- [RGB-D mapping and localization](docs/mapping/README.md)
- [Target following and ArUco experiments](docs/following/README.md)
- [ROS 2 topics, frames and sensors](docs/ros-2.md)
- [Development setup and tests](docs/development.md)
