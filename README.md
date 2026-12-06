# RoboCell

RoboCell is an experimental platform for trying out robotics algorithms and sensors in simulation. It runs a simulated TurtleBot3 Waffle Pi in MuJoCo and connects it to ROS 2.

## Quick start

From the repository root, run the command below in a graphical session with
Docker Compose and `DISPLAY` set.

```console
docker compose up
```

Use the control panel to drive the robot or try **Follow cube**. Press Ctrl+C
to stop the simulation.

![The robot follows the cube, searches when it disappears behind the wall, and resumes following around the corner.](docs/following/cube-follow.gif)

Replay of the [corridor occlusion run](docs/following/README.md#follow-through-the-u-shaped-workshop-corridor), rendered from recorded poses. The robot detects the marker again after 6.4 seconds.

## Documentation

- [Simulation setup and controls](docs/simulation.md)
- [Mapping and localization with lidar or RGB-D](docs/mapping/README.md)
- [Target following and ArUco experiments](docs/following/README.md)
- [ROS 2 topics, frames and sensors](docs/ros-2.md)
- [Development setup and tests](docs/development.md)
