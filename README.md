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

![RoboCell in RViz and MuJoCo](docs/v0.5.gif)

## Documentation

- [Simulation setup and controls](docs/simulation.md)
- [Mapping and localization with lidar or RGB-D](docs/mapping/README.md)
- [Target following and ArUco experiments](docs/following/README.md)
- [ROS 2 topics, frames and sensors](docs/ros-2.md)
- [Development setup and tests](docs/development.md)
